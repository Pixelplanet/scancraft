// The interrupted-save matrix (`docs/reports/2026-12-26-save-memory.md`): a save stopped before
// or after EVERY file operation (a child process killed on the spot, exit 86 — no clean-up runs),
// and a save whose operation FAILS instead, for an overwritten project, a first save, Save As, an
// added pass, a removed output and an unchanged project file; with an app version in between that
// saved without knowing the record. After EVERY single case: opening gives every pass, complete,
// all files of one and the same save — and then a clean Save succeeds, always, without the user
// deleting anything, and leaves exactly the files of that save (plus set-aside folders). The
// user's own similarly named files and a nested project stay untouched throughout, and a
// read-only open changes nothing on disk.
//
// The stops run in a child process (this test binary, one test, alone): the file-operation hook
// of `scancraft_io::fsutil` stops the process on the spot (exit code 86), as a killed save. The
// parent iterates the operation index until the save completes (exit 0).
//
// Run one case by hand:
// SCANCRAFT_SAVE_RECOVERY_CHILD=1 SCANCRAFT_SAVE_PHASE=1 SCANCRAFT_SAVE_SCENARIO=overwrite SCANCRAFT_SAVE_STOP=20 SCANCRAFT_SAVE_DIR=/tmp/case cargo test --release save_recovery_child -- --nocapture --test-threads=1

use std::path::{Path, PathBuf};

use scancraft_io::fsutil;

/// The child's exit codes: 86 = stopped by the hook (a killed save), 0 = the save completed,
/// 78 = the save failed (and says why on stderr).
const EXIT_STOPPED: i32 = 86;
const EXIT_FAILED: i32 = 78;

/// The scenarios of the matrix.
const SCENARIOS: &[&str] = &["overwrite", "first", "saveas", "addpass", "removeout", "sameproject"];

/// The user's own files with similar names, and a nested project with its own lock and its own
/// files, inside the project folder. Nothing may ever touch them — including a folder that looks
/// like a save folder but is not one this code writes (no owner token in its name).
const USER_FILES: &[(&str, &str)] = &[
    ("thesis.old.tmp", "the user's own file"),
    ("notes.tmp", "another program's file"),
    ("pass-1/keyframes.bin.save.tmp.txt", "not a temporary name"),
    (".scancraft-save-photos/keep.txt", "the user's own folder with a save-like name"),
    ("unfinished-save-2020-01-01-9/keep.txt", "the user's own folder with a set-aside-like name"),
    ("nested/Nested.scancraft", "{\"format\":1,\"name\":\"Nested\"}"),
    ("nested/.scancraft.lock", "{\"pid\":1,\"host\":\"other-pc\"}"),
    ("nested/pass-1/keyframes.bin", "the nested project's keyframes"),
    ("nested/pass-1/keyframes.bin.old.tmp", "the nested project's only old copy"),
];

fn user_file_names() -> Vec<&'static str> {
    USER_FILES.iter().map(|(rel, _)| *rel).collect()
}

fn create_user_files(target: &Path) {
    for (rel, content) in USER_FILES {
        let path = target.join(rel);
        std::fs::create_dir_all(path.parent().expect("a parent")).expect("the folder");
        std::fs::write(path, content.as_bytes()).expect("the user file");
    }
}

/// A small deterministic project of `passes` passes (few keyframes of few points each, with views
/// and a registration sample), a merged cloud when `merged`, no mesh, pictures, markers or
/// capture record. `version` seeds every byte that can differ, so two versions never share a
/// file's content.
fn version_project(version: u32, passes: u32, merged: bool) -> project::StoredProject {
    let keyframes = 2usize;
    let points = 12usize;
    let registration = 4usize;
    let view = || {
        scancraft_slam::FreeSpaceView::from_u16(
            16,
            12,
            scancraft_core::PinholeIntrinsics { fx: 500.0, fy: 500.0, cx: 8.0, cy: 6.0 },
            1.0,
            vec![300u16; 16 * 12],
        )
        .expect("a free-space view")
    };
    let keyframes_of = |pass: u32| -> Vec<scancraft_slam::KeyframeData> {
        (0..keyframes)
            .map(|i| scancraft_slam::KeyframeData {
                id: (pass as u64) << 32 | i as u64,
                pose: Transform::from_translation(Vec3::new(i as f32 * 0.5 + version as f32, 0.0, 300.0)),
                rmse_mm: 0.2,
                visibility_conflict: 0.01,
                new_points: points,
                discarded: false,
                keyframe: true,
                imu: None,
                centroid: Vec3::new(0.0, 0.0, 300.0 + version as f32),
                points: (0..points)
                    .map(|j| ([(j % 10) as f32 * 0.3 + version as f32, (j / 10) as f32 * 0.3, 300.0 + pass as f32], [0, 0, 127]))
                    .collect(),
                view: Some(view()),
                registration: (0..registration).map(|j| ([j as f32 * 0.1 + version as f32, 0.0, 300.0], [0, 127, 0])).collect(),
                coarse_voxels: Some(4),
                leave_out_still: false,
            })
            .collect()
    };
    let cloud = |n: usize, z: f32| {
        PointCloud::from_points(
            (0..n)
                .map(|i| Point3D::new([(i % 20) as f32 * 0.5 + version as f32, (i / 20) as f32 * 0.5, z]).with_normal([0.0, 0.0, 1.0]))
                .collect(),
        )
    };
    let stored_passes: Vec<_> = (1..=passes)
        .map(|id| {
            let mut meta = PassMeta::new(ScanConfig::default(), None, PassStart::Moved);
            meta.alignment = if id == 1 { AlignState::Reference } else { AlignState::aligned(AlignMethod::Auto, None) };
            project::StoredPass {
                id,
                name: format!("Scan {id} v{version}"),
                frames: keyframes as u64 + version as u64,
                visible: true,
                meta,
                keyframes: keyframes_of(id),
                surface: None,
                edit: None,
                rgb_keyframes: Vec::new(),
                mask: None,
                markers: Vec::new(),
                places: Vec::new(), picture_views: Vec::new(),
            }
        })
        .collect();
    project::StoredProject {
        name: "Part".into(),
        reference: Some(1),
        next_pass_id: passes + 1,
        passes: stored_passes,
        merged: merged.then(|| (cloud(40, 2.0 + version as f32), (1..=passes).collect())),
        merged_table_cut: None,
        cleaned: None,
        mesh: None,
        settings: serde_json::json!({}),
        notes: format!("version {version}"),
    }
}

/// The project a scenario starts from (saved before the interrupted one).
fn base_project(_scenario: &str) -> project::StoredProject {
    version_project(1, 2, true)
}

/// The project the interrupted save writes.
fn b_project(scenario: &str) -> project::StoredProject {
    match scenario {
        // The new save ADDS a pass (its files had no old version).
        "addpass" => version_project(2, 3, true),
        // The new save REMOVES a file (the merged cloud is gone).
        "removeout" => version_project(2, 2, false),
        // The project JSON stays byte for byte the old one; only the external scan data changes.
        "sameproject" => {
            let mut p = version_project(1, 2, true);
            p.passes[0].keyframes[0].points[0].0[0] += 0.25;
            p
        }
        _ => version_project(2, 2, true),
    }
}

/// The project a second save in a row writes (version 3).
fn c_project() -> project::StoredProject {
    version_project(3, 2, true)
}

/// Every file below `root` as (relative `/`-separated path, bytes), sorted.
fn snapshot(root: &Path) -> Vec<(String, Vec<u8>)> {
    let mut out: Vec<(String, Vec<u8>)> = fsutil::walk_files(root)
        .unwrap_or_else(|e| panic!("{}: {e}", root.display()))
        .into_iter()
        .map(|f| (f.rel, std::fs::read(&f.path).expect("a readable file")))
        .collect();
    out.sort_by(|a, b| a.0.cmp(&b.0));
    out
}

/// The first `/`-separated component of a relative path (the top-level name).
fn first_component(rel: &str) -> &str {
    rel.split('/').next().unwrap_or(rel)
}

/// Save folders (`.scancraft-save-*` with an owner token, and set-aside `unfinished-save-*`) are
/// not project files: comparisons of a folder's content ignore them.
fn is_save_folder_rel(rel: &str) -> bool {
    let first = first_component(rel);
    first.starts_with(".scancraft-save-") || first.starts_with("unfinished-save-")
}

/// The project files of a snapshot: no lock, no save folders, no user files.
fn project_files<'a>(snap: &'a [(String, Vec<u8>)], ignore: &[&str]) -> Vec<(&'a str, &'a [u8])> {
    snap.iter()
        .filter(|(rel, _)| !is_save_folder_rel(rel) && rel != ".scancraft.lock" && !ignore.contains(&rel.as_str()))
        .map(|(rel, bytes)| (rel.as_str(), bytes.as_slice()))
        .collect()
}

/// The set-aside folders of a snapshot (their files, with content).
fn set_aside_files(snap: &[(String, Vec<u8>)]) -> Vec<(String, Vec<u8>)> {
    snap.iter().filter(|(rel, _)| first_component(rel).starts_with("unfinished-save-")).cloned().collect()
}

/// No save folder with an owner token may remain (the user's own lookalike folder excepted):
/// every one was finished or set aside.
fn assert_no_token_save_folders(snap: &[(String, Vec<u8>)], ignore: &[&str], ctx: &str) {
    let left: Vec<&str> = snap
        .iter()
        .map(|(rel, _)| rel.as_str())
        .filter(|rel| first_component(rel).starts_with(".scancraft-save-") && !ignore.contains(rel))
        .collect();
    assert!(left.is_empty(), "{ctx}: a save folder is still there: {left:?}");
}

fn assert_user_files_intact(snap: &[(String, Vec<u8>)], ctx: &str) {
    for (rel, content) in USER_FILES {
        match snap.iter().find(|(r, _)| r == rel) {
            Some((_, bytes)) => assert_eq!(bytes.as_slice(), content.as_bytes(), "{ctx}: the user file {rel} changed"),
            None => panic!("{ctx}: the user file {rel} is gone"),
        }
    }
}

/// Opens the project like the app does (lock taken, the save folders settled first).
fn open_like_app(folder: &Path) -> ScanCraftApp {
    let mut app = app();
    app.open_project(folder.to_path_buf());
    finish_job(&mut app);
    app
}

/// What the app does before and during a save into `dir`: the save itself settles the save
/// folders first (finishing a recorded swap, setting the rest aside), then writes.
fn app_style_save(dir: &Path, stored: &project::StoredProject, previous: Option<&Path>) -> Result<(), String> {
    project::save_carrying(dir, stored, previous)
}

/// The reference versions of a scenario, saved with the same code path as the child.
struct Refs {
    /// The old state of the target folder (`None`: a first save there).
    a: Option<Vec<(String, Vec<u8>)>>,
    b: Vec<(String, Vec<u8>)>,
    c: Vec<(String, Vec<u8>)>,
    a_passes: usize,
    b_passes: usize,
}

fn build_refs(root: &Path, scenario: &str) -> Refs {
    let refs = root.join("refs");
    let a = match scenario {
        "first" => None,
        "saveas" => {
            // Save As: the source folder holds the old project; the target is fresh.
            let src = refs.join("source");
            project::save_carrying(&src, &base_project(scenario), None).expect("the reference source saves");
            Some(snapshot(&src))
        }
        _ => {
            let dir = refs.join("a");
            project::save_carrying(&dir, &base_project(scenario), None).expect("the reference A saves");
            Some(snapshot(&dir))
        }
    };
    let previous = (scenario == "saveas").then(|| refs.join("source"));
    let b_dir = refs.join("b");
    project::save_carrying(&b_dir, &b_project(scenario), previous.as_deref()).expect("the reference B saves");
    let b = snapshot(&b_dir);
    if scenario == "sameproject" {
        fn project(snap: &[(String, Vec<u8>)]) -> Option<&[u8]> {
            snap.iter().find(|(rel, _)| rel == "Part.scancraft").map(|(_, bytes)| bytes.as_slice())
        }
        assert_eq!(project(a.as_ref().expect("the old version")), project(&b), "the scenario must keep the project JSON identical");
        assert_ne!(
            a.as_ref().and_then(|snap| snap.iter().find(|(rel, _)| rel == "pass-1/keyframes.bin")).map(|(_, bytes)| bytes),
            b.iter().find(|(rel, _)| rel == "pass-1/keyframes.bin").map(|(_, bytes)| bytes),
            "the scenario must change the external scan data"
        );
    }
    // C is saved over the A state, as the second save of a row does.
    let c_dir = refs.join("c");
    project::save_carrying(&c_dir, &base_project(scenario), None).expect("the reference C base saves");
    project::save_carrying(&c_dir, &c_project(), None).expect("the reference C saves");
    let c = snapshot(&c_dir);
    // Saves are deterministic: the same version twice is byte for byte the same.
    let b2_dir = refs.join("b2");
    project::save_carrying(&b2_dir, &b_project(scenario), previous.as_deref()).expect("the reference B saves again");
    assert_eq!(snapshot(&b2_dir), b, "two saves of the same version differ — the matrix cannot compare bytes");
    Refs {
        a,
        b,
        c,
        a_passes: 2,
        b_passes: if scenario == "addpass" { 3 } else { 2 },
    }
}

/// The whole versions an open may show after an interrupted save of B (and optionally C): the old
/// state (where the scenario starts from one), B, and C.
fn candidates<'a>(scenario: &str, refs: &'a Refs, with_c: bool) -> Vec<(&'static str, &'a [(String, Vec<u8>)], usize)> {
    let mut out: Vec<(&'static str, &[(String, Vec<u8>)], usize)> = Vec::new();
    if !matches!(scenario, "first" | "saveas") {
        out.push(("old", refs.a.as_ref().expect("an old version"), refs.a_passes));
    }
    out.push(("new", &refs.b, refs.b_passes));
    if with_c {
        out.push(("second", &refs.c, 2));
    }
    out
}

/// Runs the child (this test binary, one test) and returns its exit code and output.
fn run_child(dir: &Path, phase: u32, scenario: &str, stop: u64) -> (i32, String) {
    let out = std::process::Command::new(std::env::current_exe().expect("the test binary"))
        .arg("save_recovery_child")
        .arg("--nocapture")
        .arg("--test-threads=1")
        .env("SCANCRAFT_SAVE_RECOVERY_CHILD", "1")
        .env("SCANCRAFT_SAVE_PHASE", phase.to_string())
        .env("SCANCRAFT_SAVE_SCENARIO", scenario)
        .env("SCANCRAFT_SAVE_STOP", stop.to_string())
        .env("SCANCRAFT_SAVE_DIR", dir)
        .output()
        .expect("the child process runs");
    let text = format!("{}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr));
    (out.status.code().unwrap_or(-1), text)
}

/// The child's work. Phase 1: build the scenario's old state, then save version B with the
/// file-operation hook armed at SCANCRAFT_SAVE_STOP — the hook stops the process on the spot.
/// Phase 2: save version C the same way (the save settles the folders of the save before it
/// first, as the app does). Runs only when spawned by the parent tests.
#[test]
fn save_recovery_child() {
    if std::env::var("SCANCRAFT_SAVE_RECOVERY_CHILD").is_err() {
        return;
    }
    let env = |k: &str| std::env::var(k).unwrap_or_else(|_| panic!("the child needs {k}"));
    let dir = PathBuf::from(env("SCANCRAFT_SAVE_DIR"));
    let phase: u32 = env("SCANCRAFT_SAVE_PHASE").parse().expect("a phase");
    let scenario = env("SCANCRAFT_SAVE_SCENARIO");
    let stop: u64 = env("SCANCRAFT_SAVE_STOP").parse().expect("a stop index");
    let target = dir.join("Part");
    let source = dir.join("Source");
    let previous: Option<&Path> = (scenario == "saveas").then_some(source.as_path());
    if phase == 1 {
        match scenario.as_str() {
            "overwrite" | "addpass" | "removeout" | "sameproject" => {
                project::save_carrying(&target, &base_project(&scenario), None).expect("the old state saves");
            }
            "saveas" => {
                project::save_carrying(&source, &base_project(&scenario), None).expect("the source saves");
            }
            "first" => {}
            other => panic!("unknown scenario {other}"),
        }
        create_user_files(&target);
    }
    fsutil::arm_op_hook(Some(stop), true);
    let stored = if phase == 1 { b_project(&scenario) } else { c_project() };
    match project::save_carrying(&target, &stored, previous) {
        Ok(()) => eprintln!("SAVE_OPS {}", fsutil::op_count()),
        Err(e) => {
            eprintln!("SAVE_FAILED {e}");
            std::process::exit(EXIT_FAILED);
        }
    }
}

/// After an interrupted save: the open shows exactly one whole version (every pass, complete, all
/// files of one and the same save) — or, where nothing was ever completed, no project at all —
/// and no save folder is left over. Then a clean Save must succeed, always, without the user
/// deleting anything, and leave exactly the files of that save (plus set-aside folders, which it
/// never touches). Returns the snapshot after the open.
fn check_open_then_clean_save(
    case: &Path,
    scenario: &str,
    ignore: &[&str],
    ctx: &str,
    whole: &[(&'static str, &[(String, Vec<u8>)], usize)],
    clean: &project::StoredProject,
    clean_ref: &[(String, Vec<u8>)],
) -> Vec<(String, Vec<u8>)> {
    let target = case.join("Part");
    let source = case.join("Source");
    let previous: Option<&Path> = (scenario == "saveas").then_some(source.as_path());
    let mut app = open_like_app(&target);
    let opened = !app.passes.is_empty();
    let pass_count = app.passes.len();
    let status = app.status.clone();
    app.shutdown();
    let after = snapshot(&target);
    assert_user_files_intact(&after, ctx);
    let pf = project_files(&after, ignore);
    if opened {
        let matches: Vec<&str> = whole
            .iter()
            .filter(|(_, reference, _)| project_files(reference, ignore) == pf)
            .map(|(name, _, _)| *name)
            .collect();
        assert_eq!(matches.len(), 1, "{ctx}: the open shows no one whole version (matches: {matches:?}, status: {status})");
        let want = whole.iter().find(|(name, _, _)| *name == matches[0]).expect("the matching candidate").2;
        assert_eq!(pass_count, want, "{ctx}: every pass of the {} version is there", matches[0]);
        assert_no_token_save_folders(&after, ignore, ctx);
    } else {
        // Nothing was ever completed (a first save died before its project file): there is no
        // project to open. Any save folder left is one without a record (the open never got to
        // settle it); the clean save below sets it aside.
        assert!(pf.is_empty(), "{ctx}: the open failed although project files are there: {status}");
    }
    // The clean save: it must succeed, always.
    let saved = app_style_save(&target, clean, previous);
    assert!(saved.is_ok(), "{ctx}: a clean save must always succeed, without the user deleting anything; got: {:?}", saved.err());
    let final_snap = snapshot(&target);
    assert_user_files_intact(&final_snap, ctx);
    assert_eq!(
        project_files(&final_snap, ignore),
        project_files(clean_ref, ignore),
        "{ctx}: the clean save must leave exactly the files of that save"
    );
    assert_no_token_save_folders(&final_snap, ignore, ctx);
    // Set-aside folders the open left are never touched by the save (new ones may appear).
    for (rel, bytes) in set_aside_files(&after) {
        match final_snap.iter().find(|(r, _)| *r == rel) {
            Some((_, now)) => assert_eq!(now, &bytes, "{ctx}: the clean save touched the set-aside file {rel}"),
            None => panic!("{ctx}: the clean save removed the set-aside file {rel}"),
        }
    }
    after
}

/// What an app version that does not know the save record does when it saves: it writes its files
/// directly into the folder (no save folder, no record) and removes what it no longer needs.
/// Everything it does not know — save folders, set-aside folders, the lock, the user's files —
/// stays as it is.
fn old_app_save(target: &Path, version: &[(String, Vec<u8>)], ignore: &[&str]) {
    for (rel, _) in snapshot(target) {
        if is_save_folder_rel(&rel) || rel == ".scancraft.lock" || ignore.contains(&rel.as_str()) {
            continue;
        }
        if !version.iter().any(|(r, _)| *r == rel) {
            let _ = std::fs::remove_file(target.join(&rel));
        }
    }
    for (rel, bytes) in version {
        let path = target.join(rel);
        std::fs::create_dir_all(path.parent().expect("a parent")).expect("the folder");
        std::fs::write(path, bytes).expect("the file");
    }
}

/// Runs one function per scenario, each on its own thread (the scenarios are independent).
fn run_scenarios(f: fn(&str)) {
    let handles: Vec<_> = SCENARIOS
        .iter()
        .map(|s| {
            let s = s.to_string();
            std::thread::spawn(move || f(&s))
        })
        .collect();
    for h in handles {
        if let Err(e) = h.join() {
            std::panic::resume_unwind(e);
        }
    }
}

/// The stop matrix: every file operation of the save, for every scenario; after each stop the
/// project is opened like the app does, and a clean save must succeed.
#[test]
fn interrupted_save_at_every_file_operation_opens_as_one_whole_version() {
    if std::env::var("SCANCRAFT_SAVE_RECOVERY_CHILD").is_ok() {
        return;
    }
    run_scenarios(run_stop_matrix);
}

fn run_stop_matrix(scenario: &str) {
    let root = temp_dir(&format!("save-stop-{scenario}"));
    let refs = build_refs(&root, scenario);
    let ignore = user_file_names();
    let whole = candidates(scenario, &refs, false);
    let mut n = 0u64;
    loop {
        let case = root.join(format!("case-{n}"));
        std::fs::create_dir_all(&case).expect("the case folder");
        let (code, out) = run_child(&case, 1, scenario, n);
        let ctx = format!("{scenario} stop={n}");
        match code {
            EXIT_STOPPED => {
                check_open_then_clean_save(&case, scenario, &ignore, &ctx, &whole, &b_project(scenario), &refs.b);
                n += 1;
            }
            0 => {
                // The save completed: the folder is exactly the new version, and the open and a
                // clean save still hold.
                check_open_then_clean_save(&case, scenario, &ignore, &format!("{ctx} completed"), &whole, &b_project(scenario), &refs.b);
                eprintln!("{scenario}: {n} stop points checked");
                break;
            }
            other => panic!("{ctx}: unexpected child exit {other}\n{out}"),
        }
        assert!(n < 600, "{scenario}: no completion after {n} stops");
    }
    let _ = std::fs::remove_dir_all(&root);
}

/// The fail matrix: an operation FAILS instead of a stop, then Save again (also failing), then
/// the project is opened like the app does, then a clean save must produce the new version whole.
#[test]
fn a_save_failing_at_every_file_operation_leaves_one_whole_version() {
    if std::env::var("SCANCRAFT_SAVE_RECOVERY_CHILD").is_ok() {
        return;
    }
    run_scenarios(run_fail_matrix);
}

fn run_fail_matrix(scenario: &str) {
    let root = temp_dir(&format!("save-fail-{scenario}"));
    let refs = build_refs(&root, scenario);
    let ignore = user_file_names();
    let whole = candidates(scenario, &refs, false);
    let case = root.join("case");
    let target = case.join("Part");
    let source = case.join("Source");
    let previous: Option<&Path> = (scenario == "saveas").then_some(source.as_path());
    let reset = |case: &Path| {
        let _ = std::fs::remove_dir_all(case.join("Part"));
        let _ = std::fs::remove_dir_all(case.join("Source"));
        match scenario {
            "overwrite" | "addpass" | "removeout" | "sameproject" => {
                app_style_save(&case.join("Part"), &base_project(scenario), None).expect("the base state saves")
            }
            "saveas" => app_style_save(&case.join("Source"), &base_project(scenario), None).expect("the source saves"),
            "first" => {}
            other => panic!("unknown scenario {other}"),
        }
        create_user_files(&case.join("Part"));
    };
    // How many file operations the save of B over the base state makes.
    reset(&case);
    fsutil::arm_op_hook(None, false);
    app_style_save(&target, &b_project(scenario), previous).expect("the probe save works");
    let total = fsutil::op_count();
    fsutil::arm_op_hook(None, false);
    assert!(total > 10, "{scenario}: only {total} operations counted");
    for m in 0..total + 2 {
        reset(&case);
        fsutil::arm_op_hook(Some(m), false);
        let r1 = app_style_save(&target, &b_project(scenario), previous);
        // Save again, also with a failing operation.
        fsutil::arm_op_hook(Some(m), false);
        let r2 = app_style_save(&target, &b_project(scenario), previous);
        fsutil::arm_op_hook(None, false);
        let ctx = format!("{scenario} fail={m} (first save {}, second {})", r1.is_ok(), r2.is_ok());
        check_open_then_clean_save(&case, scenario, &ignore, &ctx, &whole, &b_project(scenario), &refs.b);
    }
    eprintln!("{scenario}: {} fail points checked", total + 2);
    let _ = std::fs::remove_dir_all(&root);
}

/// The stop matrix with an app version in between that saved without knowing the record: after
/// every stop, an old app writes version C directly into the folder. The interrupted save's
/// folder is old news (a third project version) and is set aside; the open shows C whole, and a
/// clean save succeeds.
#[test]
fn an_old_app_version_saving_in_between_sets_the_folder_aside() {
    if std::env::var("SCANCRAFT_SAVE_RECOVERY_CHILD").is_ok() {
        return;
    }
    run_scenarios(run_inbetween_matrix);
}

fn run_inbetween_matrix(scenario: &str) {
    let root = temp_dir(&format!("save-inbetween-{scenario}"));
    let refs = build_refs(&root, scenario);
    let ignore = user_file_names();
    let whole = candidates(scenario, &refs, true);
    let only_c: Vec<(&'static str, &[(String, Vec<u8>)], usize)> = vec![("second", &refs.c, 2)];
    let mut n = 0u64;
    loop {
        let case = root.join(format!("case-{n}"));
        std::fs::create_dir_all(&case).expect("the case folder");
        let (code, out) = run_child(&case, 1, scenario, n);
        let ctx = format!("{scenario} in-between stop={n}");
        match code {
            EXIT_STOPPED => {
                let target = case.join("Part");
                let had_folder = snapshot(&target).iter().any(|(rel, _)| first_component(rel).starts_with(".scancraft-save-") && !ignore.contains(&rel.as_str()));
                old_app_save(&target, &refs.c, &ignore);
                let after = check_open_then_clean_save(&case, scenario, &ignore, &ctx, &only_c, &b_project(scenario), &refs.b);
                if had_folder {
                    assert!(
                        !set_aside_files(&after).is_empty(),
                        "{ctx}: the interrupted save's folder was not set aside beside the old app's version"
                    );
                }
                let _ = whole;
                n += 1;
            }
            0 => {
                eprintln!("{scenario}: {n} in-between stop points checked");
                break;
            }
            other => panic!("{ctx}: unexpected child exit {other}\n{out}"),
        }
        assert!(n < 600, "{scenario}: no completion after {n} stops");
    }
    let _ = std::fs::remove_dir_all(&root);
}

/// The fail matrix with an app version in between: the save fails at every operation, then an old
/// app saves version C directly. The open shows C whole (the folder set aside), and a clean save
/// succeeds.
#[test]
fn a_failed_save_with_an_old_app_version_in_between_still_saves_again() {
    if std::env::var("SCANCRAFT_SAVE_RECOVERY_CHILD").is_ok() {
        return;
    }
    run_scenarios(run_fail_inbetween_matrix);
}

fn run_fail_inbetween_matrix(scenario: &str) {
    let root = temp_dir(&format!("save-fail-inbetween-{scenario}"));
    let refs = build_refs(&root, scenario);
    let ignore = user_file_names();
    let only_c: Vec<(&'static str, &[(String, Vec<u8>)], usize)> = vec![("second", &refs.c, 2)];
    let case = root.join("case");
    let target = case.join("Part");
    let source = case.join("Source");
    let previous: Option<&Path> = (scenario == "saveas").then_some(source.as_path());
    let reset = |case: &Path| {
        let _ = std::fs::remove_dir_all(case.join("Part"));
        let _ = std::fs::remove_dir_all(case.join("Source"));
        match scenario {
            "overwrite" | "addpass" | "removeout" | "sameproject" => {
                app_style_save(&case.join("Part"), &base_project(scenario), None).expect("the base state saves")
            }
            "saveas" => app_style_save(&case.join("Source"), &base_project(scenario), None).expect("the source saves"),
            "first" => {}
            other => panic!("unknown scenario {other}"),
        }
        create_user_files(&case.join("Part"));
    };
    reset(&case);
    fsutil::arm_op_hook(None, false);
    app_style_save(&target, &b_project(scenario), previous).expect("the probe save works");
    let total = fsutil::op_count();
    fsutil::arm_op_hook(None, false);
    assert!(total > 10, "{scenario}: only {total} operations counted");
    for m in 0..total + 2 {
        reset(&case);
        fsutil::arm_op_hook(Some(m), false);
        let r1 = app_style_save(&target, &b_project(scenario), previous);
        fsutil::arm_op_hook(None, false);
        old_app_save(&target, &refs.c, &ignore);
        let ctx = format!("{scenario} fail-in-between={m} (first save {})", r1.is_ok());
        check_open_then_clean_save(&case, scenario, &ignore, &ctx, &only_c, &b_project(scenario), &refs.b);
    }
    eprintln!("{scenario}: {} fail-in-between points checked", total + 2);
    let _ = std::fs::remove_dir_all(&root);
}

/// Two interrupted saves in a row: after every stop of the first save, a second save runs and is
/// stopped too. The opened project must still be one whole version (never mixed), a save that
/// reported success is never undone by an older record, and a clean save must succeed. The full
/// cross of both saves' stop points is too slow, so it is bounded: every stop of the first save
/// with the second stopped at its first and at its last operation (or completing), and evenly
/// sampled first-save stops — where the project file was already replaced, the dangerous zone —
/// with the second save stopped at every one of its operations.
#[test]
fn two_interrupted_saves_in_a_row_stay_one_whole_version() {
    if std::env::var("SCANCRAFT_SAVE_RECOVERY_CHILD").is_ok() {
        return;
    }
    let root = temp_dir("save-recovery-twice");
    let refs = build_refs(&root, "overwrite");
    let ignore = user_file_names();
    let whole = candidates("overwrite", &refs, true);
    // When the second save reported success, the open must show exactly its version.
    let only_c: Vec<(&'static str, &[(String, Vec<u8>)], usize)> = vec![("second", &refs.c, 2)];
    let clean = b_project("overwrite");
    // Every stop point of the first save, then the second save stopped at its first operation.
    let mut late: Vec<u64> = Vec::new();
    let mut n1 = 0u64;
    loop {
        let case = root.join(format!("a-{n1}"));
        std::fs::create_dir_all(&case).expect("the case folder");
        let (code, out) = run_child(&case, 1, "overwrite", n1);
        if code == 0 {
            break;
        }
        assert_eq!(code, EXIT_STOPPED, "n1={n1}: {out}");
        let target = case.join("Part");
        let b_project_file = refs.b.iter().find(|(rel, _)| rel == "Part.scancraft").map(|(_, bytes)| bytes.clone());
        if b_project_file.is_some_and(|b| snapshot(&target).iter().any(|(rel, bytes)| rel == "Part.scancraft" && *bytes == b)) {
            late.push(n1);
        }
        let (code2, out2) = run_child(&case, 2, "overwrite", 0);
        assert!(matches!(code2, 0 | EXIT_STOPPED | EXIT_FAILED), "n1={n1}: second save exit {code2}\n{out2}");
        let ctx = format!("n1={n1} second=0 exit={code2}");
        let shown = if code2 == 0 { &only_c } else { &whole };
        check_open_then_clean_save(&case, "overwrite", &ignore, &ctx, shown, &clean, &refs.b);
        n1 += 1;
        assert!(n1 < 600, "no completion after {n1} stops");
    }
    let first_stops = n1;
    // The second save's operation count on a state that holds a recorded save folder (the most
    // settle work there can be), probed by letting it complete.
    let probe = root.join("probe");
    std::fs::create_dir_all(&probe).expect("the case folder");
    let probe_n1 = late.first().copied().unwrap_or(0);
    let (code1, out1) = run_child(&probe, 1, "overwrite", probe_n1);
    assert_eq!(code1, EXIT_STOPPED, "probe first save: {out1}");
    let (code2, out2) = run_child(&probe, 2, "overwrite", u64::MAX);
    assert_eq!(code2, 0, "the probe second save completes: {out2}");
    let ops2: u64 = out2
        .lines()
        .find_map(|l| l.trim().strip_prefix("SAVE_OPS "))
        .and_then(|n| n.trim().parse().ok())
        .expect("the child prints its operation count");
    assert!(ops2 > 1, "the second save has {ops2} operations");
    // Every stop point of the first save again, the second save stopped at its last operation.
    // Where its own operation count is smaller there, it completes — and the open must show
    // exactly its version: the last save that reported success is never undone.
    for n1 in 0..first_stops {
        let case = root.join(format!("c-{n1}"));
        std::fs::create_dir_all(&case).expect("the case folder");
        let (code1, out1) = run_child(&case, 1, "overwrite", n1);
        assert_eq!(code1, EXIT_STOPPED, "n1={n1}: {out1}");
        let (code2, out2) = run_child(&case, 2, "overwrite", ops2 - 1);
        let ctx = format!("n1={n1} second=last exit={code2}");
        let _ = match code2 {
            0 => check_open_then_clean_save(&case, "overwrite", &ignore, &ctx, &only_c, &clean, &refs.b),
            EXIT_STOPPED | EXIT_FAILED => check_open_then_clean_save(&case, "overwrite", &ignore, &ctx, &whole, &clean, &refs.b),
            other => panic!("{ctx}: unexpected child exit {other}\n{out2}"),
        };
    }
    // Where the first save had already replaced the project file, stop the second save everywhere
    // (evenly sampled: the full cross of both saves' stop points does not fit the time budget).
    let sampled: Vec<u64> = if late.len() <= 6 {
        late.clone()
    } else {
        (0..6).map(|i| late[i * late.len() / 6]).collect()
    };
    for n1 in &sampled {
        let mut m = 0u64;
        loop {
            let case = root.join(format!("b-{n1}-{m}"));
            std::fs::create_dir_all(&case).expect("the case folder");
            let (code1, out1) = run_child(&case, 1, "overwrite", *n1);
            assert_eq!(code1, EXIT_STOPPED, "n1={n1}: {out1}");
            let (code2, out2) = run_child(&case, 2, "overwrite", m);
            let ctx = format!("n1={n1} m={m} exit={code2}");
            if code2 == 0 {
                // The second save completed: exactly its version, and the open and a clean save hold.
                check_open_then_clean_save(&case, "overwrite", &ignore, &format!("{ctx} completed"), &only_c, &clean, &refs.b);
                break;
            }
            assert!(matches!(code2, EXIT_STOPPED | EXIT_FAILED), "{ctx}: {out2}");
            check_open_then_clean_save(&case, "overwrite", &ignore, &ctx, &whole, &clean, &refs.b);
            m += 1;
            assert!(m < 600, "n1={n1}: no completion after {m} stops");
        }
    }
    eprintln!(
        "two-in-a-row checked over {first_stops} first-save stops (second save at its first and last operation), {} late ones in depth, second save has {ops2} operations",
        sampled.len()
    );
    let _ = std::fs::remove_dir_all(&root);
}

/// A save folder whose record names a program on another computer that may still be running: a
/// save that holds no lock and the read-only open (while the lock file still names that owner)
/// refuse with one plain sentence and touch nothing. The open that holds the project's lock knows
/// a save of another host is over (a save always runs under the lock) and finishes the swap.
#[test]
fn a_record_of_a_maybe_running_program_is_not_touched() {
    if std::env::var("SCANCRAFT_SAVE_RECOVERY_CHILD").is_ok() {
        return;
    }
    let root = temp_dir("save-running-owner");
    let refs = build_refs(&root, "overwrite");
    let ignore = user_file_names();
    let target = root.join("case/Part");
    app_style_save(&target, &base_project("overwrite"), None).expect("the old state saves");
    create_user_files(&target);
    // A real crashed save: the record and every staged file in the save folder, nothing swapped
    // yet (while the app runs a held file is put back at once, rule 3 — an unfinished swap exists
    // only after a crash, so the state is built the way a crash leaves it).
    let staged: Vec<(&str, &[u8])> = refs.b.iter().map(|(rel, bytes)| (rel.as_str(), bytes.as_slice())).collect();
    let folder = scancraft_io::fsutil::save::interrupted_save_for_test(&target, "Part.scancraft", &staged, &[]);
    // Give the record a foreign owner (another computer's save: it cannot be checked from here).
    let record_path = folder.join("commit.json");
    let mut record: serde_json::Value = serde_json::from_slice(&std::fs::read(&record_path).unwrap()).unwrap();
    record["owner"] = serde_json::to_value(scancraft_io::lock::Owner {
        app: "ScanCraft 0.3.0".into(),
        pid: 4242,
        host: "other-pc".into(),
        process_started_ms: None,
        since: 0,
        token: "foreign".into(),
    })
    .unwrap();
    std::fs::write(&record_path, serde_json::to_vec(&record).unwrap()).unwrap();
    // A save without the project's lock (the library path): the remote owner may still be running;
    // the save refuses and touches nothing.
    let before = snapshot(&target);
    let refused = app_style_save(&target, &b_project("overwrite"), None);
    assert!(refused.is_err(), "a save without the lock beside a maybe-running one must refuse");
    assert_eq!(snapshot(&target), before, "the refused save touched nothing");
    // The read-only open (which holds no lock) refuses while the project's lock file still names
    // that very owner.
    let owner = scancraft_io::lock::Owner {
        app: "ScanCraft 0.3.0".into(),
        pid: 4242,
        host: "other-pc".into(),
        process_started_ms: None,
        since: 0,
        token: "foreign".into(),
    };
    std::fs::write(target.join(".scancraft.lock"), serde_json::to_vec_pretty(&owner).unwrap()).unwrap();
    let before_ro = snapshot(&target);
    let mut app = open_read_only_like_app(&target);
    assert!(app.passes.is_empty(), "the read-only open of a maybe-running save must refuse: {}", app.status);
    assert!(app.status.contains("may still be saving"), "the refusal says why: {}", app.status);
    app.shutdown();
    assert_eq!(snapshot(&target), before_ro, "the refused read-only open touched nothing");
    // The other computer ends and lets go of its lock. The open takes the project's lock now, and
    // whoever holds it knows that a save of another host is over (a save always runs under the
    // lock): the open finishes the swap and shows the new version whole.
    std::fs::remove_file(target.join(".scancraft.lock")).unwrap();
    let whole = candidates("overwrite", &refs, false);
    check_open_then_clean_save(&root.join("case"), "overwrite", &ignore, "lock held: the remote save is over", &whole, &b_project("overwrite"), &refs.b);
    let _ = std::fs::remove_dir_all(&root);
}

/// Opens the folder the way the lock question's Open Read-Only does (a foreign holder's lock is
/// in place): the question is offered, then the read-only open runs.
fn open_read_only_like_app(folder: &Path) -> ScanCraftApp {
    let mut app = app();
    app.open_project(folder.to_path_buf());
    finish_job(&mut app);
    assert!(app.lock_prompt.is_some(), "the lock question is offered");
    app.open_read_only();
    finish_job(&mut app);
    app
}

/// A foreign holder's lock file (another computer): the lock question applies.
fn foreign_lock(target: &Path) {
    let owner = scancraft_io::lock::Owner {
        app: "ScanCraft 0.4.0".into(),
        pid: 999_999,
        host: "other-pc".into(),
        process_started_ms: None,
        since: 0,
        token: "foreign".into(),
    };
    std::fs::write(target.join(".scancraft.lock"), serde_json::to_vec_pretty(&owner).expect("the lock")).expect("the lock file");
}

/// A read-only open changes nothing on the disk: without a record it opens as usual; with a
/// record whose files are partly in place it refuses in one plain sentence (opening normally
/// finishes the save); where nothing was replaced yet, or every file is in place, it opens the
/// whole state that lies on disk and says so.
#[test]
fn a_read_only_open_changes_nothing_and_says_what_it_found() {
    if std::env::var("SCANCRAFT_SAVE_RECOVERY_CHILD").is_ok() {
        return;
    }
    let root = temp_dir("save-recovery-readonly");
    let refs = build_refs(&root, "overwrite");
    let case = root.join("case");
    let target = case.join("Part");
    let reset = |case: &Path| {
        let _ = std::fs::remove_dir_all(case.join("Part"));
        app_style_save(&case.join("Part"), &base_project("overwrite"), None).expect("the old state saves");
        create_user_files(&case.join("Part"));
    };
    // A crashed save over the old state: the record and every staged file in the save folder.
    // While the app runs, a held file is put back at once (rule 3) — an unfinished swap exists
    // only after a crash, so the state is built the way a crash leaves it. `swapped` names the
    // files whose swap had completed when the crash came (old file in `old/`, new file in place).
    let crashed = |case: &Path, swapped: &[&str]| -> PathBuf {
        let staged: Vec<(&str, &[u8])> = refs.b.iter().map(|(rel, bytes)| (rel.as_str(), bytes.as_slice())).collect();
        let folder = scancraft_io::fsutil::save::interrupted_save_for_test(&case.join("Part"), "Part.scancraft", &staged, &[]);
        for rel in swapped {
            let old = folder.join("old").join(rel);
            std::fs::create_dir_all(old.parent().expect("a parent")).unwrap();
            std::fs::rename(case.join("Part").join(rel), &old).expect("the old file aside");
            std::fs::rename(folder.join(rel), case.join("Part").join(rel)).expect("the new file in place");
        }
        folder
    };
    // Case 1: a save folder without a record (a save killed while writing its files): the
    // read-only open opens the old state as usual and changes nothing.
    reset(&case);
    let junk = target.join(".scancraft-save-1-2-3");
    std::fs::create_dir_all(junk.join("pass-1")).unwrap();
    std::fs::write(junk.join("owner.json"), serde_json::to_vec(&scancraft_io::lock::Owner::this_process()).unwrap()).unwrap();
    std::fs::write(junk.join("pass-1/keyframes.bin"), b"half a keyframe file").unwrap();
    foreign_lock(&target);
    let before = snapshot(&target);
    let mut app = open_read_only_like_app(&target);
    assert_eq!(app.passes.len(), refs.a_passes, "the old state opens read-only: {}", app.status);
    assert_eq!(snapshot(&target), before, "case 1: nothing on disk changed (the folder is not set aside read-only)");
    app.shutdown();
    // Case 2: a record whose files are partly in place (the data files new, the project file
    // still old): refused in one plain sentence.
    reset(&case);
    let data_files: Vec<&str> = refs.b.iter().map(|(rel, _)| rel.as_str()).filter(|rel| *rel != "Part.scancraft").collect();
    crashed(&case, &data_files);
    foreign_lock(&target);
    let before = snapshot(&target);
    let mut app = open_read_only_like_app(&target);
    assert!(app.passes.is_empty(), "a partly swapped state is not shown as a project: {}", app.status);
    assert!(app.status.contains("partly in place"), "the refusal says why: {}", app.status);
    assert_eq!(snapshot(&target), before, "case 2: nothing on disk changed");
    app.shutdown();
    // Case 3: the same record, but nothing was put in place yet (the old state lies whole): the
    // read-only open reads it and says so.
    reset(&case);
    crashed(&case, &[]);
    foreign_lock(&target);
    let before = snapshot(&target);
    let mut app = open_read_only_like_app(&target);
    assert_eq!(app.passes.len(), refs.a_passes, "the old state opens read-only: {}", app.status);
    assert_eq!(snapshot(&target), before, "case 3: nothing on disk changed");
    app.shutdown();
    // Case 4: every file is in place (the swap reached its last file): the new state lies whole
    // on disk and opens with a notice.
    reset(&case);
    let all_files: Vec<&str> = refs.b.iter().map(|(rel, _)| rel.as_str()).collect();
    crashed(&case, &all_files);
    foreign_lock(&target);
    let before = snapshot(&target);
    let mut app = open_read_only_like_app(&target);
    assert_eq!(app.passes.len(), refs.b_passes, "the new state opens read-only: {}", app.status);
    assert_eq!(snapshot(&target), before, "case 4: nothing on disk changed");
    app.shutdown();
    let _ = std::fs::remove_dir_all(&root);
}

/// F13: Add Project settles an interrupted save like Open does. A partly swapped folder (new
/// pass files, old project file) is never imported as a mix: the project's lock is taken and the
/// save settled before anything is read, so the added passes are the finished save's, whole. A
/// folder another program holds the lock for refuses with one plain sentence and imports nothing.
#[test]
fn add_project_settles_an_interrupted_save_like_open_does() {
    if std::env::var("SCANCRAFT_SAVE_RECOVERY_CHILD").is_ok() {
        return;
    }
    let root = temp_dir("add-project-settles");
    let refs = build_refs(&root, "overwrite");
    let ignore = user_file_names();
    let target = root.join("case/Part");
    app_style_save(&target, &base_project("overwrite"), None).expect("the old state saves");
    create_user_files(&target);
    // A crashed save, half swapped: the pass files are new, the project file still old — the mix
    // F13 imported silently. (While the app runs a held file is put back at once, rule 3, so the
    // state is built the way a crash leaves it.)
    let staged: Vec<(&str, &[u8])> = refs.b.iter().map(|(rel, bytes)| (rel.as_str(), bytes.as_slice())).collect();
    let folder = scancraft_io::fsutil::save::interrupted_save_for_test(&target, "Part.scancraft", &staged, &[]);
    for (rel, _) in refs.b.iter().filter(|(rel, _)| rel != "Part.scancraft") {
        let old = folder.join("old").join(rel);
        std::fs::create_dir_all(old.parent().expect("a parent")).unwrap();
        std::fs::rename(target.join(rel), &old).expect("the old file aside");
        std::fs::rename(folder.join(rel), target.join(rel)).expect("the new file in place");
    }
    // Add Project: the lock is taken and the save settled (finished) before anything is read.
    let mut first = app();
    first.add_project(target.clone());
    finish_job(&mut first);
    assert_eq!(first.passes.len(), refs.b_passes, "the finished save is added whole: {}", first.status);
    assert_eq!(first.passes[0].name, "Scan 1 v2", "the new version, not the old project file: {}", first.status);
    let after = snapshot(&target);
    assert_eq!(project_files(&after, &ignore), project_files(&refs.b, &ignore), "the disk is the new version whole");
    assert_no_token_save_folders(&after, &ignore, "after the add");
    first.shutdown();
    // A folder another program holds the lock for: refused with one plain sentence, nothing read.
    let mut other = app();
    foreign_lock(&target);
    other.add_project(target.clone());
    finish_job(&mut other);
    assert!(other.passes.is_empty(), "nothing imported: {}", other.status);
    assert!(other.status.contains("Could not add the project"), "one plain sentence: {}", other.status);
    other.shutdown();
    let _ = std::fs::remove_dir_all(&root);
}

/// A failed folder save must not move the staging originals into that folder's only raw copy.
/// An empty directory at a required file's place is not another project, but its rename fails
/// after the raw staging and the save record; Save As into a fresh folder must still get the raw.
#[test]
fn save_as_after_a_failed_folder_save_brings_the_staged_raw_recording() {
    let root = temp_dir("save-as-after-failed-raw-stage");
    let mut app = app();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    let staging = root.join("staging");
    std::fs::create_dir_all(staging.join("pass-1")).unwrap();
    std::fs::write(staging.join("pass-1/raw.bin"), b"the only recording").unwrap();
    app.project.staging = Some(staging.clone());
    let first = root.join("A");
    std::fs::create_dir_all(first.join("pass-1/keyframes.bin")).unwrap();
    app.save_project(first.clone());
    finish_job(&mut app);
    assert!(app.project.path.is_none(), "the obstructed save succeeded: {}", app.status);
    assert_eq!(std::fs::read(staging.join("pass-1/raw.bin")).unwrap(), b"the only recording", "the failed save left no original for Save As: {}", app.status);
    let second = root.join("B");
    app.save_project(second.clone());
    finish_job(&mut app);
    assert_eq!(app.project.path.as_deref(), Some(second.as_path()), "{}", app.status);
    assert_eq!(std::fs::read(second.join("pass-1/raw.bin")).unwrap(), b"the only recording");
    assert!(app.project.staging.is_none(), "the finished move leaves no staging original: {}", app.status);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&root);
}

#[test]
fn a_raw_staging_failure_stops_the_save_and_a_retry_brings_the_recording() {
    let root = temp_dir("raw-staging-failure");
    let mut app = app();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    let staging = root.join("staging");
    std::fs::create_dir_all(staging.join("pass-1")).unwrap();
    std::fs::write(staging.join("pass-1/raw.bin"), b"the only recording").unwrap();
    app.project.staging = Some(staging.clone());
    let first = root.join("A");
    // A directory is not another project's file, so no conflict question hides the save fault.
    std::fs::create_dir_all(first.join("pass-1/raw.bin")).unwrap();
    app.save_project(first.clone());
    finish_job(&mut app);
    assert!(app.project.path.is_none(), "a save without its raw recording was published: {}", app.status);
    assert_eq!(std::fs::read(staging.join("pass-1/raw.bin")).unwrap(), b"the only recording");
    let second = root.join("B");
    app.save_project(second.clone());
    finish_job(&mut app);
    assert_eq!(app.project.path.as_deref(), Some(second.as_path()), "{}", app.status);
    assert_eq!(std::fs::read(second.join("pass-1/raw.bin")).unwrap(), b"the only recording");
    assert!(app.project.staging.is_none(), "the retry finishes the raw move: {}", app.status);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&root);
}

#[test]
fn an_existing_bundle_save_retries_a_retained_raw_recording() {
    let root = temp_dir("existing-bundle-raw-retry");
    let mut app = app();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    let staging = root.join("staging");
    std::fs::create_dir_all(staging.join("pass-1")).unwrap();
    std::fs::write(staging.join("pass-1/raw.bin"), b"first recording").unwrap();
    app.project.staging = Some(staging.clone());
    let bundle = root.join("A.scancraftz");
    app.save_project(bundle.clone());
    finish_job(&mut app);
    assert_eq!(app.project.path.as_deref(), Some(bundle.as_path()), "{}", app.status);
    let work = app.project.store.work_dir().expect("the bundle working folder");
    let published = work.join("pass-1/raw.bin");
    assert_eq!(std::fs::read(&published).unwrap(), b"first recording");
    // A retained staging original beside a missing working-folder copy is the state a failed
    // move leaves. Saving this same bundle must heal it, not publish the project without the raw.
    std::fs::remove_file(&published).unwrap();
    std::fs::create_dir_all(staging.join("pass-1")).unwrap();
    std::fs::write(staging.join("pass-1/raw.bin"), b"retained recording").unwrap();
    app.project.staging = Some(staging.clone());
    app.save_project(bundle.clone());
    finish_job(&mut app);
    assert_eq!(std::fs::read(&published).unwrap(), b"retained recording", "the existing-bundle arm never retried the staging original: {}", app.status);
    assert!(app.project.staging.is_none(), "the healed move leaves no staging original: {}", app.status);
    release(&mut app);
    let _ = std::fs::remove_dir_all(&root);
}

#[test]
fn an_enumeration_error_keeps_the_saved_staging_folder() {
    let root = temp_dir("raw-enumeration-error");
    let staging = root.join("staging");
    std::fs::create_dir_all(staging.join("pass-1")).unwrap();
    let raw = staging.join("pass-1/raw.bin");
    std::fs::write(&raw, b"the only recording").unwrap();
    let project = root.join("project");
    let mut retained = Some(staging.clone());
    FAIL_RAW_ENUMERATION.with(|fail| fail.set(true));
    clear_saved_staging(Some(&project), &mut retained);
    assert_eq!(std::fs::read(&raw).unwrap(), b"the only recording", "an enumeration error let the cleanup delete the only raw copy");
    assert_eq!(retained.as_deref(), Some(staging.as_path()), "the tab must keep the folder for a retry");
    let _ = std::fs::remove_dir_all(&root);
}

/// A first Save as Bundle writes the project into a fresh working folder before the ZIP is
/// written. If the ZIP write fails, that folder may hold the only copy of the scan: it must stay
/// and open, not be closed and removed as an incomplete working folder.
#[test]
fn a_failed_first_bundle_save_keeps_its_written_working_folder() {
    let root = temp_dir("failed-first-bundle-keeps-work");
    let mut app = app();
    let work_root = root.join("work");
    app.prefs.work_root = Some(work_root.clone());
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    let bundle = root.join("A.scancraftz");
    // The ZIP temporary file cannot be created. The folder save has already completed by then.
    std::fs::create_dir_all(fsutil::tmp_path(&bundle)).unwrap();
    app.save_project(bundle.clone());
    finish_job(&mut app);
    assert!(app.project.path.is_none(), "the obstructed bundle save succeeded: {}", app.status);
    assert!(app.status.contains("project files stay"), "the failure does not say where the copy is: {}", app.status);
    let folders: Vec<PathBuf> = std::fs::read_dir(&work_root)
        .expect("the working-folder root stays")
        .map(|entry| entry.expect("a working-folder entry").path())
        .filter(|path| path.is_dir())
        .collect();
    assert_eq!(folders.len(), 1, "the written working folder was removed: {}", app.status);
    let mut reopened = open_like_app(&folders[0]);
    assert_eq!(reopened.passes.len(), 1, "the retained copy does not open: {}", reopened.status);
    assert!(folders[0].join("pass-1/surface.ply").is_file(), "the retained pass has no surface");
    reopened.shutdown();
    release(&mut app);
    let _ = std::fs::remove_dir_all(&root);
}

/// The fault this redesign fixes (docs/reports/2026-12-26-save-memory.md): on the old branch a
/// save that failed while writing its files left staged files behind, and every later save of the
/// project was refused until the user found and deleted files by hand. This test states the
/// requirement — a user must always be able to save again — and failed on that branch.
#[test]
fn save_again_after_a_full_drive_works_without_deleting_anything() {
    if std::env::var("SCANCRAFT_SAVE_RECOVERY_CHILD").is_ok() {
        return;
    }
    let root = temp_dir("save-again-after-full-drive");
    let target = root.join("Part");
    app_style_save(&target, &base_project("overwrite"), None).expect("the base state saves");
    create_user_files(&target);
    let ignore = user_file_names();
    let old = snapshot(&target);
    // The drive fills up while the new save is writing its files.
    fsutil::fail_writes_after(Some(2_000));
    let failed = app_style_save(&target, &b_project("overwrite"), None);
    fsutil::fail_writes_after(None);
    assert!(failed.is_err(), "the save must fail on a full drive");
    // Nothing is left over from the failed save: the project on disk is untouched and whole, and
    // no save folder stays (a failure before the record deletes its own folder at once).
    let after_fail = snapshot(&target);
    assert_eq!(project_files(&after_fail, &ignore), project_files(&old, &ignore), "the failed save touched the project on disk");
    assert_no_token_save_folders(&after_fail, &ignore, "after the failed save");
    assert_user_files_intact(&after_fail, "after the failed save");
    // The user makes room and saves again. This must succeed — no deleting files by hand.
    let again = app_style_save(&target, &b_project("overwrite"), None);
    assert!(
        again.is_ok(),
        "saving again after room was made must succeed, not be refused; got: {:?}",
        again.err()
    );
    let refs = build_refs(&root, "overwrite");
    let snap = snapshot(&target);
    assert_eq!(
        project_files(&snap, &ignore),
        project_files(&refs.b, &ignore),
        "the save after room was made must leave exactly the new version"
    );
    assert_no_token_save_folders(&snap, &ignore, "after the save that followed");
    assert_user_files_intact(&snap, "the save after room was made");
    let _ = std::fs::remove_dir_all(&root);
}

/// The same requirement for a save killed while writing its files (power loss, the app killed):
/// the record-less folder it leaves behind must not block the next save — the next save sets it
/// aside and writes its own. The kill runs in a child process, stopped on the spot by the hook
/// while its files are being written (before its record exists).
#[test]
fn save_again_after_a_save_killed_while_writing_works() {
    if std::env::var("SCANCRAFT_SAVE_RECOVERY_CHILD").is_ok() {
        return;
    }
    let root = temp_dir("save-again-after-killed-write");
    let refs = build_refs(&root, "overwrite");
    let ignore = user_file_names();
    // Find a stop index that kills the save while it is writing (a save folder without a record).
    let mut n = 0u64;
    let case = loop {
        let case = root.join(format!("case-{n}"));
        std::fs::create_dir_all(&case).expect("the case folder");
        let (code, out) = run_child(&case, 1, "overwrite", n);
        assert_eq!(code, EXIT_STOPPED, "stop={n}: the child must be killed, not finish: {out}");
        let target = case.join("Part");
        let recordless = snapshot(&target).iter().any(|(rel, _)| {
            let first = first_component(rel);
            first.starts_with(".scancraft-save-") && !ignore.contains(&rel.as_str()) && !rel.ends_with("commit.json")
        }) && !snapshot(&target).iter().any(|(rel, _)| rel.ends_with("commit.json"));
        if recordless {
            break case;
        }
        n += 1;
        assert!(n < 600, "no stop point kills the save while writing");
    };
    let target = case.join("Part");
    // The project on disk is untouched and whole: the kill happened before anything was replaced.
    let killed = snapshot(&target);
    let old = refs.a.as_ref().expect("an old version");
    assert_eq!(project_files(&killed, &ignore), project_files(old, &ignore), "the killed save touched the project on disk");
    // Saving again must succeed — the record-less folder is set aside, not blocking.
    let again = app_style_save(&target, &b_project("overwrite"), None);
    assert!(
        again.is_ok(),
        "saving again after a killed write must succeed, not be refused; got: {:?}",
        again.err()
    );
    let snap = snapshot(&target);
    assert_eq!(
        project_files(&snap, &ignore),
        project_files(&refs.b, &ignore),
        "the save after the killed write must leave exactly the new version"
    );
    assert_no_token_save_folders(&snap, &ignore, "after the save that followed");
    assert!(!set_aside_files(&snap).is_empty(), "the killed save's folder is set aside, not deleted");
    assert_user_files_intact(&snap, "the save after the killed write");
    let _ = std::fs::remove_dir_all(&root);
}

// ------------------------------------------------------- Review findings 3, 4, 6, 7h (run 4)
// Finding 3: Add Project with the project FILE path settled nothing (recover_save got the file,
// not the folder) and imported a half-swapped mix. Finding 4: the lock it takes refused a
// read-only folder. Finding 6: a failed first save left the staged raw recordings in the target.
// Finding 7h: no test failed when "no save while a recorder is active" was switched off.

/// A unsaved tab with one pass and its raw recording still in the staging folder (as
/// `unsaved_with_recording` in the audit tests builds it).
fn unsaved_tab_with_staged_recording(dir: &Path) -> ScanCraftApp {
    let mut app = app();
    app.prefs.work_root = Some(dir.join("work"));
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    let staging = dir.join("work/captures/1-1");
    std::fs::create_dir_all(staging.join("pass-1")).unwrap();
    std::fs::write(staging.join("pass-1/raw.bin"), b"the only recording").unwrap();
    app.project.staging = Some(staging);
    app
}

/// Finding 3: Add Project… with the project file (not the folder) settles an interrupted save
/// under the project's lock before it reads, exactly like Open — a half-swapped folder is never
/// imported as a mix, whatever form the dialog returned.
#[test]
fn f3_add_project_with_the_project_file_settles_the_interrupted_save() {
    let root = temp_dir("f3-add-project-file");
    let refs = build_refs(&root, "overwrite");
    let target = root.join("case/Part");
    app_style_save(&target, &base_project("overwrite"), None).expect("the old state saves");
    // A crashed save of the new version, then a crash mid-swap: one pass file is in place (its
    // old copy aside in the save folder), the rest is still old.
    let staged: Vec<(&str, &[u8])> = refs.b.iter().map(|(rel, bytes)| (rel.as_str(), bytes.as_slice())).collect();
    let folder = scancraft_io::fsutil::save::interrupted_save_for_test(&target, "Part.scancraft", &staged, &[]);
    let swapped = refs
        .b
        .iter()
        .map(|(rel, _)| rel.as_str())
        .find(|rel| rel.starts_with("pass-1/") && target.join(rel).is_file())
        .expect("a pass file of the new version");
    let oldcopy = folder.join("old").join(swapped);
    std::fs::create_dir_all(oldcopy.parent().unwrap()).unwrap();
    std::fs::rename(target.join(swapped), &oldcopy).unwrap();
    std::fs::rename(folder.join(swapped), target.join(swapped)).unwrap();
    // Add Project… with the FILE the dialog returned, not the folder.
    let mut app = app();
    app.add_project(target.join("Part.scancraft"));
    finish_job(&mut app);
    assert!(!app.status.contains("Could not add"), "{}", app.status);
    assert_eq!(app.passes.len(), refs.b_passes, "the settled project is imported: {}", app.status);
    // The settle finished the save: the folder is the new version wholly, and no save folder
    // is left (on the unfixed code the record stayed and the mix was imported).
    let after: Vec<(String, Vec<u8>)> = snapshot(&target).into_iter().filter(|(rel, _)| rel != ".scancraft.lock").collect();
    assert_eq!(after, refs.b, "the imported project is one whole version, not a mix");
    assert!(!scancraft_io::fsutil::save_record_may_exist(&target), "the interrupted save was settled");
    app.shutdown();
    let _ = std::fs::remove_dir_all(&root);
}

/// Finding 4: Add Project… reads a read-only folder. The lock cannot be created there, so the
/// save folders are only inspected (which writes nothing) instead of refusing the add.
#[test]
fn f4_add_project_reads_a_read_only_folder() {
    let root = temp_dir("f4-add-readonly");
    let refs = build_refs(&root, "overwrite");
    let target = root.join("case/Part");
    app_style_save(&target, &base_project("overwrite"), None).expect("the old state saves");
    let mut perms = std::fs::metadata(&target).unwrap().permissions();
    perms.set_readonly(true);
    std::fs::set_permissions(&target, perms).unwrap();
    let mut app = app();
    app.add_project(target.clone());
    finish_job(&mut app);
    let mut perms = std::fs::metadata(&target).unwrap().permissions();
    perms.set_readonly(false);
    std::fs::set_permissions(&target, perms).unwrap();
    assert!(!app.status.contains("Could not add"), "a read-only folder is added, not refused: {}", app.status);
    assert_eq!(app.passes.len(), refs.a_passes, "the read-only project is imported: {}", app.status);
    app.shutdown();
    let _ = std::fs::remove_dir_all(&root);
}

/// Finding 6: a first save that fails after the raw recordings were staged leaves none of them
/// in the target — the originals stay in staging, and the next save works. (On the unfixed code
/// the staged copy stayed and the retry asked about "the data of another project".)
#[test]
fn f6_a_failed_first_save_leaves_no_raw_recording_in_the_target() {
    let dir = temp_dir("f6-failed-first-save");
    let mut app = unsaved_tab_with_staged_recording(&dir);
    let target = dir.join("Part");
    std::fs::create_dir_all(&target).unwrap();
    // The project file cannot be put in place: a directory sits where it goes, so the write
    // fails after the raw recording was staged.
    std::fs::create_dir_all(target.join("Part.scancraft")).unwrap();
    app.save_project(target.clone());
    finish_job(&mut app);
    assert!(app.status.contains("Could not save"), "{}", app.status);
    assert!(!target.join("pass-1/raw.bin").exists(), "the staged recording is removed again: {}", app.status);
    let left: Vec<String> = std::fs::read_dir(&target).unwrap().flatten().map(|e| e.file_name().to_string_lossy().into_owned()).collect();
    assert!(
        left.iter().all(|n| n == "Part.scancraft" || n == ".scancraft.lock" || target.join(n).is_dir()),
        "no files of the save are left (empty folders are harmless): {left:?}"
    );
    // The original is still in staging, and the next save (the obstacle gone) works.
    let staged = app.project.staging.clone().unwrap().join("pass-1/raw.bin");
    assert_eq!(std::fs::read(&staged).ok().as_deref(), Some(b"the only recording".as_slice()), "the original stays in staging");
    std::fs::remove_dir_all(target.join("Part.scancraft")).unwrap();
    app.save_project(target.clone());
    finish_job(&mut app);
    assert!(app.status.starts_with("Saved"), "the next save works: {}", app.status);
    assert_eq!(std::fs::read(target.join("pass-1/raw.bin")).unwrap(), b"the only recording");
    app.shutdown();
    let _ = std::fs::remove_dir_all(&dir);
}

/// Finding 7h: a save refuses while a recorder of the pass is still active — the capture files
/// are still being written. Switching the refusal off lets the save run over the active capture.
#[test]
fn f7h_a_save_refuses_while_a_recorder_is_still_active() {
    let dir = temp_dir("f7h-recorder-active");
    let mut app = unsaved_tab_with_staged_recording(&dir);
    // The pass's capture record holds a live recording whose writer has not finished: a
    // RawRecorder on a file of its own (not the staged one) holds the stats unfinished.
    let capture = crate::capture::CaptureLog::shared();
    let stats = scancraft_driver::recording::RecordStats::new();
    {
        let mut log = capture.lock().unwrap();
        log.live.push(crate::capture::LiveRecording { segment: 0, main: stats.clone(), rgb: scancraft_driver::recording::RecordStats::new(), main_on: true, rgb_on: false });
    }
    app.passes[0].meta.capture = Some(capture);
    let elsewhere = dir.join("elsewhere/raw.bin");
    let recorder = scancraft_driver::recording::RawRecorder::open_with(
        &elsewhere,
        false,
        stats.clone(),
        1 << 20,
        scancraft_driver::recording::RecorderOptions { compress: false, threads: 1 },
    )
    .unwrap();
    assert!(!app.capture_files_final(std::time::Duration::from_millis(100)), "the active recorder is seen");
    let target = dir.join("Part");
    app.save_project(target.clone());
    finish_job(&mut app);
    assert!(app.status.contains("still being written"), "the save refuses while the recorder runs: {}", app.status);
    assert!(!target.join("pass-1/raw.bin").exists(), "nothing was published: {}", app.status);
    // The recorder ends: the next save works.
    drop(recorder);
    assert!(scancraft_driver::recording::wait_finished(&[stats], std::time::Duration::from_secs(5)));
    app.save_project(target.clone());
    finish_job(&mut app);
    assert!(app.status.starts_with("Saved"), "the save works once the capture has stopped: {}", app.status);
    app.shutdown();
    let _ = std::fs::remove_dir_all(&dir);
}

// ------------------------------------------------------- Review finding A (run 5)
// Finding A: a failed save whose record is kept (the swap failed AND the put-back failed too)
// must not remove the recordings it staged into the target: a later open finishes that swap,
// and the finished project names those files. On the unfixed code the raw recording was
// removed, and the open that finished the swap published a project pointing at a file that no
// longer existed.

/// Finding A: the kept record keeps the staged raw recording, and the open that finishes the
/// swap finds it in place. Unix only: the hold is a folder without search permission, which is
/// how another program holding every file of a folder open looks on Windows (there the app
/// tests use the injected hooks instead; this timing scenario needs a real filesystem hold).
#[cfg(unix)]
#[test]
fn a_a_failed_save_with_a_kept_record_keeps_its_staged_raw_recording() {
    use std::os::unix::fs::PermissionsExt;
    let dir = temp_dir("a-kept-record-keeps-raw");
    let mut app = app();
    app.prefs.work_root = Some(dir.join("work"));
    // Pass 1 carries the raw recording and a large surface: its surface.ply is written first and
    // re-verified (read and hashed) at the swap, which opens a wide window between the record and
    // the first rename. Pass 2 is small and holds nothing but its own files.
    let points: Vec<Point3D> = (0..6_000_000u32)
        .map(|i| Point3D::new([(i % 1000) as f32 * 0.1, (i / 1000) as f32 * 0.1, 1.0]).with_normal([0.0, 0.0, 1.0]))
        .collect();
    add_fixed_pass(&mut app, 1, points, Transform::default());
    add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
    app.passes[0].meta.raw_recording = Some("pass-1/raw.bin".to_string());
    let staging = dir.join("work/captures/1-1");
    std::fs::create_dir_all(staging.join("pass-1")).unwrap();
    std::fs::write(staging.join("pass-1/raw.bin"), b"the only recording").unwrap();
    app.project.staging = Some(staging.clone());
    let target = dir.join("Part");
    std::fs::create_dir_all(target.join("pass-2")).unwrap();
    // Once the record is written, take every search permission on pass-2 away: the swap fails
    // when it reaches pass-2's files, and the put-back cannot look at their places either, so
    // the record is kept — exactly the state finding A is about. Pass-1 (the recording) stays
    // writable throughout, so the removal finding A is about can really happen on the unfixed
    // code. (Before the record the places are read, so the hold must come after it; the
    // re-verification read of the large staged surface.ply keeps the window wide.)
    let watcher = {
        let target = target.clone();
        std::thread::spawn(move || {
            let deadline = std::time::Instant::now() + std::time::Duration::from_secs(120);
            loop {
                let record = std::fs::read_dir(&target)
                    .ok()
                    .into_iter()
                    .flatten()
                    .flatten()
                    .map(|e| e.path())
                    .find(|p| p.file_name().is_some_and(|n| n.to_string_lossy().starts_with(".scancraft-save-")))
                    .map(|d| d.join("commit.json"));
                if record.is_some_and(|p| p.exists()) {
                    let mut perms = std::fs::metadata(target.join("pass-2")).unwrap().permissions();
                    perms.set_mode(0o000);
                    std::fs::set_permissions(target.join("pass-2"), perms).unwrap();
                    return true;
                }
                if std::time::Instant::now() > deadline {
                    return false;
                }
                std::thread::yield_now();
            }
        })
    };
    app.save_project(target.clone());
    finish_job(&mut app);
    assert!(watcher.join().unwrap(), "the save never wrote its record: {}", app.status);
    assert!(app.status.contains("Could not save"), "the hold must fail the save: {}", app.status);
    assert!(
        app.status.contains("the record of this save is kept"),
        "the swap and the put-back both fail, so the record is kept: {}",
        app.status
    );
    assert!(scancraft_io::fsutil::save_record_may_exist(&target), "the record is still there");
    // The way back is open again.
    let mut perms = std::fs::metadata(target.join("pass-2")).unwrap().permissions();
    perms.set_mode(0o755);
    std::fs::set_permissions(target.join("pass-2"), perms).unwrap();
    // Finding A: the staged recording stays — the swap a later open finishes names it. (On the
    // unfixed code the failed save removed it again, and the open that finished the swap
    // published a project pointing at a file that no longer existed.)
    assert_eq!(
        std::fs::read(target.join("pass-1/raw.bin")).ok().as_deref(),
        Some(b"the only recording".as_slice()),
        "the kept record's raw recording was removed: {}",
        app.status
    );
    assert_eq!(
        std::fs::read(staging.join("pass-1/raw.bin")).ok().as_deref(),
        Some(b"the only recording".as_slice()),
        "the staging original stays"
    );
    app.project.staging = None; // nothing may remove the staging folder behind the test's back
    release(&mut app);
    let mut opened = open_like_app(&target);
    assert!(!opened.status.contains("Could not open"), "{}", opened.status);
    assert_eq!(opened.passes.len(), 2, "the finished project is read: {}", opened.status);
    assert_eq!(opened.passes[0].meta.raw_recording.as_deref(), Some("pass-1/raw.bin"));
    assert_eq!(
        std::fs::read(target.join("pass-1/raw.bin")).ok().as_deref(),
        Some(b"the only recording".as_slice()),
        "the finished project's raw recording is gone: {}",
        opened.status
    );
    assert!(!scancraft_io::fsutil::save_record_may_exist(&target), "the finished save's folder is gone");
    assert!(
        !std::fs::read_dir(&target).unwrap().flatten().any(|e| e.file_name().to_string_lossy().starts_with("unfinished-save-")),
        "the swap was finished, not set aside: {}",
        opened.status
    );
    opened.shutdown();
    let _ = std::fs::remove_dir_all(&dir);
}

/// Finding D (run 5), app side, folder arm: a save that fails after settling an earlier
/// interrupted save says what the settle did as well. The tab's own folder holds an
/// unresolvable record (set aside: "may hold files of two saves"), and the save then fails on
/// an obstacle. On the unfixed code only the save's own error was shown.
#[test]
fn d_a_failed_save_says_what_the_settle_did() {
    let dir = temp_dir("d-failed-save-says-settle");
    let mut app = app();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    let target = dir.join("Part");
    app.save_project(target.clone());
    finish_job(&mut app);
    assert!(app.status.starts_with("Saved"), "{}", app.status);
    let project_file = std::fs::read_dir(&target)
        .unwrap()
        .flatten()
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .find(|n| n.ends_with(".scancraft"))
        .expect("the project file");
    // An interrupted save in the tab's own folder that can neither be finished nor put back: a
    // staged file is lost and its place was written by somebody else.
    let staged: Vec<(&str, &[u8])> = vec![(project_file.as_str(), b"new project file"), ("pass-1/views.bin", b"new views!!")];
    let save_folder = scancraft_io::fsutil::save::interrupted_save_for_test(&target, &project_file, &staged, &[]);
    std::fs::remove_file(save_folder.join("pass-1/views.bin")).unwrap();
    std::fs::write(target.join("pass-1/views.bin"), b"foreign views!").unwrap();
    // A second pass whose keyframes cannot be put in place: a directory sits where they go.
    add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
    std::fs::create_dir_all(target.join("pass-2/keyframes.bin")).unwrap();
    app.save_project(target.clone());
    finish_job(&mut app);
    assert!(app.status.contains("Could not save"), "{}", app.status);
    assert!(
        app.status.contains("may hold files of two saves"),
        "the settle's sentence survives the failed save: {}",
        app.status
    );
    assert!(
        std::fs::read_dir(&target).unwrap().flatten().any(|e| e.file_name().to_string_lossy().starts_with("unfinished-save-")),
        "the set-aside folder is kept: {}",
        app.status
    );
    // The obstacle gone, the next save works.
    std::fs::remove_dir_all(target.join("pass-2/keyframes.bin")).unwrap();
    app.save_project(target.clone());
    finish_job(&mut app);
    assert!(app.status.starts_with("Saved"), "the next save works: {}", app.status);
    app.shutdown();
    let _ = std::fs::remove_dir_all(&dir);
}

/// Finding D (run 5), app side, bundle arm: the same in a bundle tab's working folder, which is
/// the tab's own and never asked about.
#[test]
fn d_a_failed_bundle_save_says_what_the_settle_did() {
    let dir = temp_dir("d-failed-bundle-save-says-settle");
    let mut app = app();
    app.prefs.work_root = Some(dir.join("work"));
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    let bundle = dir.join("A.scancraftz");
    app.save_project(bundle.clone());
    finish_job(&mut app);
    assert!(app.status.starts_with("Saved"), "{}", app.status);
    let work = app.project.store.work_dir().expect("the bundle working folder");
    let project_file = std::fs::read_dir(&work)
        .unwrap()
        .flatten()
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .find(|n| n.ends_with(".scancraft"))
        .expect("the project file");
    let staged: Vec<(&str, &[u8])> = vec![(project_file.as_str(), b"new project file"), ("pass-1/views.bin", b"new views!!")];
    let save_folder = scancraft_io::fsutil::save::interrupted_save_for_test(&work, &project_file, &staged, &[]);
    std::fs::remove_file(save_folder.join("pass-1/views.bin")).unwrap();
    std::fs::write(work.join("pass-1/views.bin"), b"foreign views!").unwrap();
    add_fixed_pass(&mut app, 2, table_and_block(), Transform::default());
    std::fs::create_dir_all(work.join("pass-2/keyframes.bin")).unwrap();
    app.save_project(bundle.clone());
    finish_job(&mut app);
    assert!(app.status.contains("Could not save"), "{}", app.status);
    assert!(
        app.status.contains("may hold files of two saves"),
        "the settle's sentence survives the failed save: {}",
        app.status
    );
    std::fs::remove_dir_all(work.join("pass-2/keyframes.bin")).unwrap();
    app.save_project(bundle.clone());
    finish_job(&mut app);
    assert!(app.status.starts_with("Saved"), "the next save works: {}", app.status);
    app.shutdown();
    let _ = std::fs::remove_dir_all(&dir);
}

/// Finding C (run 5): Add Project… accepts what Open accepts. A folder whose project file is not
/// in place — a crash between its two renames, or an interrupted first save — is settled first,
/// not refused as holding no project. On the unfixed code both adds refuse before any settle.
#[test]
fn c_add_project_settles_a_folder_whose_project_file_is_not_in_place() {
    let root = temp_dir("c-add-project-no-project-file");
    let refs = build_refs(&root, "overwrite");
    // (a) A crash between the project file's two renames: every pass file is swapped (old copies
    // aside in the save folder), the old project file is aside too and the new one still staged.
    let target = root.join("case/Part");
    app_style_save(&target, &base_project("overwrite"), None).expect("the old state saves");
    let staged: Vec<(&str, &[u8])> = refs.b.iter().map(|(rel, bytes)| (rel.as_str(), bytes.as_slice())).collect();
    let folder = scancraft_io::fsutil::save::interrupted_save_for_test(&target, "Part.scancraft", &staged, &[]);
    for (rel, _) in refs.b.iter().filter(|(rel, _)| rel != "Part.scancraft") {
        let old = folder.join("old").join(rel);
        std::fs::create_dir_all(old.parent().expect("a parent")).unwrap();
        std::fs::rename(target.join(rel), &old).expect("the old file aside");
        std::fs::rename(folder.join(rel), target.join(rel)).expect("the new file in place");
    }
    let oldp = folder.join("old").join("Part.scancraft");
    std::fs::create_dir_all(oldp.parent().unwrap()).unwrap();
    std::fs::rename(target.join("Part.scancraft"), &oldp).unwrap();
    assert!(!target.join("Part.scancraft").exists(), "no project file in place");
    let mut first_app = app();
    first_app.add_project(target.clone());
    finish_job(&mut first_app);
    assert_eq!(first_app.passes.len(), refs.b_passes, "the settled project is imported: {}", first_app.status);
    assert!(target.join("Part.scancraft").is_file(), "the settle finished the swap: {}", first_app.status);
    assert!(!scancraft_io::fsutil::save_record_may_exist(&target), "the interrupted save was settled");
    first_app.shutdown();
    // (b) An interrupted first save: the folder holds only the save folder with its staged files.
    let first = root.join("case/First");
    std::fs::create_dir_all(&first).unwrap();
    let staged: Vec<(&str, &[u8])> = refs.b.iter().map(|(rel, bytes)| (rel.as_str(), bytes.as_slice())).collect();
    scancraft_io::fsutil::save::interrupted_save_for_test(&first, "Part.scancraft", &staged, &[]);
    let mut second_app = app();
    second_app.add_project(first.clone());
    finish_job(&mut second_app);
    assert_eq!(second_app.passes.len(), refs.b_passes, "the finished first save is imported: {}", second_app.status);
    assert!(first.join("Part.scancraft").is_file(), "the settle finished the first save: {}", second_app.status);
    second_app.shutdown();
    let _ = std::fs::remove_dir_all(&root);
}

/// Finding C (run 5): a lock failure on a read-only filesystem (write-protected media) takes the
/// read-only look like a permission error does, not a refusal. (The end-to-end case on a real
/// read-only mount was verified by hand on Linux; a committed test cannot mount.)
#[test]
fn c_a_read_only_filesystem_lock_failure_takes_the_read_only_look() {
    assert!(crate::app::project_ops::lock_read_only(&std::io::Error::from(std::io::ErrorKind::PermissionDenied)));
    assert!(crate::app::project_ops::lock_read_only(&std::io::Error::from(std::io::ErrorKind::ReadOnlyFilesystem)));
    assert!(!crate::app::project_ops::lock_read_only(&std::io::Error::from(std::io::ErrorKind::Other)));
}

/// Run 6, third review, point 1, bundle arm: after `input.write` succeeded, a failing
/// `work.save` returned through `?` and dropped `write_note` — the warning of the settle that ran
/// before it ("may hold files of two saves") never appeared. On the unfixed code only the
/// bundle's own error was shown. Unix only: the obstacle is the bundle's folder without write
/// permission, so writing the bundle fails after the project write into the working folder.
#[cfg(unix)]
#[test]
fn r6_a_bundle_save_error_carries_the_settle_warning() {
    use std::os::unix::fs::PermissionsExt;
    let dir = temp_dir("r6-bundle-save-error-carries-notice");
    let mut app = app();
    app.prefs.work_root = Some(dir.join("work"));
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    let bundle = dir.join("A.scancraftz");
    app.save_project(bundle.clone());
    finish_job(&mut app);
    assert!(app.status.starts_with("Saved"), "{}", app.status);
    let work = app.project.store.work_dir().expect("the bundle working folder");
    let project_file = std::fs::read_dir(&work)
        .unwrap()
        .flatten()
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .find(|n| n.ends_with(".scancraft"))
        .expect("the project file");
    // An interrupted save in the working folder that can neither be finished nor put back: a
    // staged file is lost and its place was written by somebody else.
    let staged: Vec<(&str, &[u8])> = vec![(project_file.as_str(), b"new project file"), ("pass-1/views.bin", b"new views!!")];
    let save_folder = scancraft_io::fsutil::save::interrupted_save_for_test(&work, &project_file, &staged, &[]);
    std::fs::remove_file(save_folder.join("pass-1/views.bin")).unwrap();
    std::fs::write(work.join("pass-1/views.bin"), b"foreign views!").unwrap();
    // The bundle itself cannot be written: its folder is read-only. The project write into the
    // working folder succeeds first, so the failure is the bundle's own, after `input.write`.
    let mut perms = std::fs::metadata(&dir).unwrap().permissions();
    perms.set_mode(0o555);
    std::fs::set_permissions(&dir, perms).unwrap();
    app.save_project(bundle.clone());
    finish_job(&mut app);
    let mut perms = std::fs::metadata(&dir).unwrap().permissions();
    perms.set_mode(0o755);
    std::fs::set_permissions(&dir, perms).unwrap();
    assert!(app.status.contains("Could not save"), "{}", app.status);
    assert!(
        app.status.contains("may hold files of two saves"),
        "the settle's warning survives the failed bundle write: {}",
        app.status
    );
    // The obstacle gone, the next save works.
    app.save_project(bundle.clone());
    finish_job(&mut app);
    assert!(app.status.starts_with("Saved"), "the next save works: {}", app.status);
    app.shutdown();
    let _ = std::fs::remove_dir_all(&dir);
}

/// Run 6, third review, point 1, Add Project: the notice of the settle that ran before the read
/// was dropped when the read failed. On the unfixed code only the read's own error was shown.
/// Unix only: the obstacle is a pass file without read permission, so the read after the settle
/// fails.
#[cfg(unix)]
#[test]
fn r6_add_project_read_error_carries_the_settle_notice() {
    use std::os::unix::fs::PermissionsExt;
    let root = temp_dir("r6-add-project-read-error");
    let mut first = app();
    add_fixed_pass(&mut first, 1, table_and_block(), Transform::default());
    let target = root.join("Part");
    first.save_project(target.clone());
    finish_job(&mut first);
    assert!(first.status.starts_with("Saved"), "{}", first.status);
    first.shutdown();
    let project_file = std::fs::read_dir(&target)
        .unwrap()
        .flatten()
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .find(|n| n.ends_with(".scancraft"))
        .expect("the project file");
    // An interrupted save that can neither be finished nor put back: settled (set aside, with its
    // warning) before the read.
    let staged: Vec<(&str, &[u8])> = vec![(project_file.as_str(), b"new project file"), ("pass-1/views.bin", b"new views!!")];
    let save_folder = scancraft_io::fsutil::save::interrupted_save_for_test(&target, &project_file, &staged, &[]);
    std::fs::remove_file(save_folder.join("pass-1/views.bin")).unwrap();
    std::fs::write(target.join("pass-1/views.bin"), b"foreign views!").unwrap();
    // The read after the settle fails: a pass file another program holds open (no read
    // permission). The record does not cover it, so the settle itself is unaffected.
    let held = target.join("pass-1/keyframes.bin");
    let mut perms = std::fs::metadata(&held).unwrap().permissions();
    perms.set_mode(0o000);
    std::fs::set_permissions(&held, perms).unwrap();
    let mut app = app();
    app.add_project(target.clone());
    finish_job(&mut app);
    let mut perms = std::fs::metadata(&held).unwrap().permissions();
    perms.set_mode(0o644);
    std::fs::set_permissions(&held, perms).unwrap();
    assert!(app.status.contains("Could not add the project"), "{}", app.status);
    assert!(
        app.status.contains("may hold files of two saves"),
        "the settle's notice survives the failed read: {}",
        app.status
    );
    app.shutdown();
    let _ = std::fs::remove_dir_all(&root);
}

/// Run 6, third review, point 3, app side: when the set-aside itself fails, its sentence is
/// carried both as the refusal and as a notice, and the app wrapped it once more — the same
/// sentence appeared three times in one message. Each layer must add only what the error does not
/// already contain. Unix only: the obstacle is the project folder without write permission, so
/// the set-aside rename fails.
#[cfg(unix)]
#[test]
fn r6_the_settle_sentence_appears_once_in_a_refused_save() {
    use std::os::unix::fs::PermissionsExt;
    let dir = temp_dir("r6-sentence-once");
    let mut app = app();
    add_fixed_pass(&mut app, 1, table_and_block(), Transform::default());
    let target = dir.join("Part");
    app.save_project(target.clone());
    finish_job(&mut app);
    assert!(app.status.starts_with("Saved"), "{}", app.status);
    let project_file = std::fs::read_dir(&target)
        .unwrap()
        .flatten()
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .find(|n| n.ends_with(".scancraft"))
        .expect("the project file");
    // An interrupted save that can neither be finished nor put back.
    let staged: Vec<(&str, &[u8])> = vec![(project_file.as_str(), b"new project file"), ("pass-1/views.bin", b"new views!!")];
    let save_folder = scancraft_io::fsutil::save::interrupted_save_for_test(&target, &project_file, &staged, &[]);
    std::fs::remove_file(save_folder.join("pass-1/views.bin")).unwrap();
    std::fs::write(target.join("pass-1/views.bin"), b"foreign views!").unwrap();
    // The set-aside cannot run: the project folder is read-only. Its sentence is then carried as
    // refusal and as notice, by the library and again by the app.
    let mut perms = std::fs::metadata(&target).unwrap().permissions();
    perms.set_mode(0o555);
    std::fs::set_permissions(&target, perms).unwrap();
    app.save_project(target.clone());
    finish_job(&mut app);
    let mut perms = std::fs::metadata(&target).unwrap().permissions();
    perms.set_mode(0o755);
    std::fs::set_permissions(&target, perms).unwrap();
    assert!(app.status.contains("Could not save"), "{}", app.status);
    let count = app.status.matches("may hold files of two saves").count();
    assert_eq!(count, 1, "the sentence appears exactly once, not once per layer: {}", app.status);
    app.shutdown();
    let _ = std::fs::remove_dir_all(&dir);
}

/// Review finding: the first save of an older `project.json` folder could be interrupted after the
/// moved stub replaced `project.json` but before the new `.scancraft` file was placed — and then
/// no way of opening found the project (the file dialog, a drop on the window and Add Project all
/// ask `OpenTarget::of`, which only looked at folders). Now the `project.json` file of a folder
/// with an interrupted save is an open target too, and the open finishes the save.
#[test]
fn opening_project_json_of_an_interrupted_legacy_first_save_finishes_the_save() {
    let dir = temp_dir("legacy-open");
    let old = dir.join("Old");
    std::fs::create_dir_all(&old).unwrap();
    // The state the old swap order left after a crash between its two renames: the moved stub in
    // place of project.json, the new project file still staged in the save folder, the record
    // pending.
    let project = scancraft_io::project::ProjectFile {
        format: scancraft_io::project::FORMAT_VERSION,
        name: "Old".into(),
        reference_pass: None,
        next_pass_id: 1,
        passes: vec![],
        outputs: vec![],
        settings: serde_json::json!({}),
        notes: "old notes".into(),
        merged_table_cut: None,
        other: serde_json::Map::new(),
    };
    std::fs::write(old.join("project.json"), serde_json::to_vec_pretty(&project).unwrap()).unwrap();
    let mut updated = project.clone();
    updated.notes = "edited".into();
    let new_bytes = serde_json::to_vec_pretty(&updated).unwrap();
    let stub = serde_json::json!({
        "format": scancraft_io::project::MOVED_STUB_FORMAT,
        "name": "Old",
        "moved_to": "Old.scancraft",
    });
    let stub_bytes = serde_json::to_vec_pretty(&stub).unwrap();
    let save_dir = scancraft_io::fsutil::save::interrupted_save_for_test(
        &old,
        "Old.scancraft",
        &[("Old.scancraft", &new_bytes), ("project.json", &stub_bytes)],
        &[],
    );
    // Place the stub only, as the crash between the two renames left it.
    std::fs::create_dir_all(save_dir.join("old")).unwrap();
    std::fs::rename(old.join("project.json"), save_dir.join("old").join("project.json")).unwrap();
    std::fs::rename(save_dir.join("project.json"), old.join("project.json")).unwrap();

    // Every way in asks OpenTarget::of: the folder, and the project.json file.
    assert!(matches!(crate::storage::OpenTarget::of(&old), Some(crate::storage::OpenTarget::Folder(_))));
    assert!(
        matches!(
            crate::storage::OpenTarget::of(&old.join("project.json")),
            Some(crate::storage::OpenTarget::Folder(_))
        ),
        "the project.json file of an interrupted first save is an open target"
    );

    // Opening it finishes the interrupted save: the project opens whole, with the new state.
    let mut app = app();
    app.open_project(old.join("project.json"));
    finish_job(&mut app);
    assert!(!app.status.contains("Could not open"), "{}", app.status);
    assert_eq!(app.project.name, "Old");
    assert_eq!(app.project.notes, "edited", "the finished save's state: {}", app.status);
    assert!(old.join("Old.scancraft").is_file(), "the staged project file was placed");
    app.shutdown();
    let _ = std::fs::remove_dir_all(&dir);
}
