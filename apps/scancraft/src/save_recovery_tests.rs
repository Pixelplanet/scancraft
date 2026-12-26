// The interrupted-save matrix (`docs/reports/2026-12-26-save-memory.md`, review findings 1-2):
// a save stopped before or after EVERY file operation (write, sync, link, rename, remove), with
// hard links and without, for an overwritten project, a first save and Save As — then the project
// is opened like the app does, and every pass must be there, complete, all files from one and the
// same save. The same with an operation that FAILS instead of a stop, followed by Save again,
// also when that fails too. The user's own similarly named files and a nested project stay
// untouched throughout, and a read-only open changes nothing on disk.
//
// The stops run in a child process (this test binary, one test, alone): the file-operation hook
// of `scancraft_io::fsutil` stops the process on the spot (exit code 86), as a killed save — no
// clean-up runs. The parent iterates the operation index until the save completes (exit 0).
//
// Run one case by hand:
// SCANCRAFT_SAVE_RECOVERY_CHILD=1 SCANCRAFT_SAVE_PHASE=1 SCANCRAFT_SAVE_SCENARIO=overwrite SCANCRAFT_SAVE_STOP=20 SCANCRAFT_SAVE_LINKS=1 SCANCRAFT_SAVE_DIR=/tmp/case cargo test --release save_recovery_child -- --nocapture --test-threads=1

use std::path::{Path, PathBuf};

use crate::storage::Store;
use scancraft_io::fsutil;

/// The child's exit codes: 86 = stopped by the hook (a killed save), 0 = the save completed,
/// 77 = the app's before-save refusal (the record of the save before is still there),
/// 78 = the save failed (and says why on stderr).
const EXIT_STOPPED: i32 = 86;
const EXIT_REFUSED: i32 = 77;
const EXIT_FAILED: i32 = 78;

/// The user's own files with similar names, and a nested project with its own lock and its own
/// leftovers, inside the project folder. Nothing may ever touch them.
const USER_FILES: &[(&str, &str)] = &[
    ("thesis.old.tmp", "the user's own file"),
    ("notes.tmp", "another program's file"),
    ("pass-1/keyframes.bin.save.tmp.txt", "not a temporary name"),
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

/// A small deterministic project of `passes` passes (3 keyframes of 40 points each, with views
/// and a registration sample), a merged cloud when `merged`, no mesh, pictures, markers or
/// capture record. `version` seeds every byte that can differ, so two versions never share a
/// file's content.
fn version_project(version: u32, passes: u32, merged: bool) -> project::StoredProject {
    let keyframes = 3usize;
    let points = 40usize;
    let registration = 8usize;
    let view = || {
        scancraft_slam::FreeSpaceView::from_u16(
            32,
            24,
            scancraft_core::PinholeIntrinsics { fx: 500.0, fy: 500.0, cx: 16.0, cy: 12.0 },
            1.0,
            vec![300u16; 32 * 24],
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
            }
        })
        .collect();
    project::StoredProject {
        name: "Part".into(),
        reference: Some(1),
        next_pass_id: passes + 1,
        passes: stored_passes,
        merged: merged.then(|| (cloud(120, 2.0 + version as f32), (1..=passes).collect())),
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
        // The done mark, not the project hash, must decide whether this save completed.
        "sameproject" => {
            let mut p = version_project(1, 2, true);
            p.passes[0].keyframes[0].points[0].0[0] += 0.25;
            p
        }
        _ => version_project(2, 2, true),
    }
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

/// The names of the save record and the lock: never part of a version comparison.
const RECORD_NAMES: &[&str] = &[
    fsutil::SAVE_JOURNAL_FILE,
    fsutil::SAVE_DONE_FILE,
    ".scancraft-save.json.tmp",
    ".scancraft-save.done.tmp",
    ".scancraft.lock",
];

fn is_leftover(rel: &str) -> bool {
    rel.ends_with(".save.tmp") || rel.ends_with(".old.tmp")
}

/// The regular files of a snapshot: no record, no lock, no save leftovers, no user files.
fn regular<'a>(snap: &'a [(String, Vec<u8>)], ignore: &[&str]) -> Vec<(&'a str, &'a [u8])> {
    snap.iter()
        .filter(|(rel, _)| !RECORD_NAMES.contains(&rel.as_str()) && !is_leftover(rel) && !ignore.contains(&rel.as_str()))
        .map(|(rel, bytes)| (rel.as_str(), bytes.as_slice()))
        .collect()
}

fn same_regular(actual: &[(String, Vec<u8>)], reference: &[(String, Vec<u8>)], ignore: &[&str]) -> bool {
    let a = regular(actual, ignore);
    let r = regular(reference, ignore);
    a.len() == r.len() && a.iter().zip(r.iter()).all(|((ar, ab), (rr, rb))| ar == rr && ab == rb)
}

fn assert_same_regular(actual: &[(String, Vec<u8>)], reference: &[(String, Vec<u8>)], ignore: &[&str], ctx: &str) {
    fn names_of<'a>(v: &[(&'a str, &'a [u8])]) -> Vec<&'a str> {
        v.iter().map(|(rel, _)| *rel).collect()
    }
    let a = regular(actual, ignore);
    let r = regular(reference, ignore);
    assert_eq!(names_of(&a), names_of(&r), "{ctx}: the file set differs");
    for ((ar, ab), (rr, rb)) in a.iter().zip(r.iter()) {
        assert_eq!(ab, rb, "{ctx}: {ar} (expected {rr}) differs in content");
    }
}

/// Every save leftover in the folder must still be a copy of its base file from one of the
/// references. An old copy is made only after its staged write finished, so it must be exact. A
/// staged new copy can have been stopped in the middle of a write: it must be an exact prefix of
/// a referenced new version, never an unrelated or truncated-old byte sequence.
fn assert_leftovers_intact(snap: &[(String, Vec<u8>)], refs: &[&[(String, Vec<u8>)]], ignore: &[&str], ctx: &str) {
    for (rel, bytes) in snap {
        if ignore.contains(&rel.as_str()) || !is_leftover(rel) {
            continue;
        }
        let (base, old_copy) = rel
            .strip_suffix(".old.tmp")
            .map(|base| (base, true))
            .or_else(|| rel.strip_suffix(".save.tmp").map(|base| (base, false)))
            .expect("a leftover suffix");
        let ok = refs.iter().any(|m| {
            m.iter().any(|(r, b)| {
                r == base && if old_copy { b == bytes } else { bytes.len() <= b.len() && b.starts_with(bytes) }
            })
        });
        assert!(ok, "{ctx}: leftover {rel} is no intact copy or write prefix of {base} — a copy was destroyed");
    }
}

/// No journal-listed file may vanish altogether. Current files are complete renames, so their
/// bytes must be exactly one referenced version; old and staged copies are checked by
/// `assert_leftovers_intact` (a staged write may legitimately be a prefix).
fn assert_journal_copies(snap: &[(String, Vec<u8>)], journal: &[u8], refs: &[&[(String, Vec<u8>)]], ctx: &str) {
    let journal: fsutil::SaveJournal = serde_json::from_slice(journal).expect("the child wrote a readable save record");
    for file in &journal.files {
        let old = format!("{}.old.tmp", file.path);
        let save = format!("{}.save.tmp", file.path);
        let present = [file.path.as_str(), old.as_str(), save.as_str()]
            .iter()
            .any(|rel| snap.iter().any(|(r, _)| r == rel));
        assert!(present, "{ctx}: every copy of journal-listed {} is gone", file.path);
        if let Some((_, bytes)) = snap.iter().find(|(rel, _)| rel == &file.path) {
            let known = refs.iter().any(|reference| reference.iter().any(|(rel, b)| rel == &file.path && b == bytes));
            assert!(known, "{ctx}: current {} matches no complete reference version", file.path);
        }
    }
}

fn assert_user_files_intact(snap: &[(String, Vec<u8>)], ctx: &str) {
    for (rel, content) in USER_FILES {
        match snap.iter().find(|(r, _)| r == rel) {
            Some((_, bytes)) => assert_eq!(bytes.as_slice(), content.as_bytes(), "{ctx}: the user file {rel} changed"),
            None => panic!("{ctx}: the user file {rel} is gone"),
        }
    }
}

fn assert_no_leftovers(snap: &[(String, Vec<u8>)], ignore: &[&str], ctx: &str) {
    let left: Vec<&str> = snap
        .iter()
        .map(|(rel, _)| rel.as_str())
        .filter(|rel| is_leftover(rel) && !ignore.contains(rel))
        .collect();
    assert!(left.is_empty(), "{ctx}: leftovers remain after a completed save: {left:?}");
}

/// Opens the project like the app does (lock taken, an interrupted save recovered first).
fn open_like_app(folder: &Path) -> ScanCraftApp {
    let mut app = app();
    app.open_project(folder.to_path_buf());
    finish_job(&mut app);
    app
}

/// What the app does before and during a save into `dir`: recover an interrupted save first,
/// refuse while the record of the save before it is still there, then write.
fn app_style_save(dir: &Path, stored: &project::StoredProject, previous: Option<&Path>) -> Result<(), String> {
    let recovery = fsutil::recover_interrupted_save(dir);
    if fsutil::save_journal_path(dir).exists() {
        return Err(format!("the record of the save before this one is still there ({recovery:?})"));
    }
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
    project::save_carrying(&c_dir, &version_project(3, 2, true), None).expect("the reference C saves");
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

/// Runs the child (this test binary, one test) and returns its exit code and output.
fn run_child(dir: &Path, phase: u32, scenario: &str, stop: u64, links: bool) -> (i32, String) {
    let out = std::process::Command::new(std::env::current_exe().expect("the test binary"))
        .arg("save_recovery_child")
        .arg("--nocapture")
        .arg("--test-threads=1")
        .env("SCANCRAFT_SAVE_RECOVERY_CHILD", "1")
        .env("SCANCRAFT_SAVE_PHASE", phase.to_string())
        .env("SCANCRAFT_SAVE_SCENARIO", scenario)
        .env("SCANCRAFT_SAVE_STOP", stop.to_string())
        .env("SCANCRAFT_SAVE_LINKS", if links { "1" } else { "0" })
        .env("SCANCRAFT_SAVE_DIR", dir)
        .output()
        .expect("the child process runs");
    let text = format!("{}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr));
    (out.status.code().unwrap_or(-1), text)
}

/// The child's work. Phase 1: build the scenario's old state, then save version B with the
/// file-operation hook armed at SCANCRAFT_SAVE_STOP — the hook stops the process on the spot.
/// Phase 2: what the app does before a save (recover, refuse while the record is there), then
/// save version C the same way. Runs only when spawned by the parent tests.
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
    let no_links = env("SCANCRAFT_SAVE_LINKS") == "0";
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
    } else {
        // Phase 2: the app's before-save sequence, then the next save.
        let recovery = fsutil::recover_interrupted_save(&target);
        if fsutil::save_journal_path(&target).exists() {
            eprintln!("SAVE_REFUSED {recovery:?}");
            std::process::exit(EXIT_REFUSED);
        }
    }
    fsutil::arm_op_hook(Some(stop), true);
    fsutil::block_replacing(None, no_links);
    let stored = if phase == 1 { b_project(&scenario) } else { version_project(3, 2, true) };
    match project::save_carrying(&target, &stored, previous) {
        Ok(()) => {}
        Err(e) => {
            eprintln!("SAVE_FAILED {e}");
            std::process::exit(EXIT_FAILED);
        }
    }
}

fn without_lock(snap: &[(String, Vec<u8>)]) -> Vec<(String, Vec<u8>)> {
    snap.iter().filter(|(rel, _)| rel != ".scancraft.lock").cloned().collect()
}

/// The opened project must be one whole version: every regular file byte for byte one reference,
/// every pass there, and leftovers only as intact copies or prefixes of an interrupted write.
fn check_consistent(target: &Path, scenario: &str, refs: &Refs, ignore: &[&str], ctx: &str) {
    let journal_bytes = std::fs::read(fsutil::save_journal_path(target)).ok();
    let journal_before = journal_bytes.is_some();
    let before = snapshot(target);
    let mut app = open_like_app(target);
    let post = snapshot(target);
    let opened = !app.passes.is_empty();
    let pass_count = app.passes.len();
    let status = app.status.clone();
    let opened_seen = match &app.project.store {
        Store::Folder { seen, .. } => seen.lock().ok().and_then(|seen| *seen),
        _ => None,
    };
    app.shutdown();
    assert_user_files_intact(&post, ctx);
    let old = match scenario {
        "first" | "saveas" => None,
        _ => refs.a.as_ref(),
    };
    if old.is_none() && opened {
        assert!(opened_seen.is_some(), "{ctx}: a rolled-forward first save must open with its conflict stamp: {status}");
    }
    let mut all_refs: Vec<&[(String, Vec<u8>)]> = vec![&refs.b, &refs.c];
    if let Some(a) = old {
        all_refs.push(a);
    }
    if let Some(journal) = journal_bytes.as_deref() {
        assert_journal_copies(&post, journal, &all_refs, ctx);
    }
    let mut candidates: Vec<(&str, &[(String, Vec<u8>)], usize)> = Vec::new();
    if let Some(a) = old {
        candidates.push(("old", a, refs.a_passes));
    }
    candidates.push(("new", &refs.b, refs.b_passes));
    candidates.push(("second", &refs.c, 2));
    if !journal_before {
        // No record: the recovery touched nothing at all. A completed save can have removed its
        // record already (its done mark or the final stop can still be there), so any one whole
        // reference version is valid, not just the old one.
        assert_eq!(without_lock(&post), without_lock(&before), "{ctx}: an open without a record changed the disk");
        let matches: Vec<&str> = candidates
            .iter()
            .filter(|(_, reference, _)| same_regular(&post, reference, ignore))
            .map(|(name, _, _)| *name)
            .collect();
        if matches.len() == 1 {
            let (_, _, want_passes) = candidates.iter().find(|(name, _, _)| *name == matches[0]).expect("the matching candidate");
            assert!(opened, "{ctx}: the whole {} project must open, status: {status}", matches[0]);
            assert_eq!(pass_count, *want_passes, "{ctx}: every pass of the {} version is there", matches[0]);
        } else if matches.is_empty() && old.is_none() && regular(&post, ignore).is_empty() {
            assert!(!opened, "{ctx}: no record and no project file — the open must fail, status: {status}");
        } else {
            panic!("{ctx}: without a record the folder is not exactly one whole version (matches: {matches:?}, status: {status})");
        }
        assert_leftovers_intact(&post, &all_refs, ignore, ctx);
        return;
    }
    // A record was there: the open recovered it. Exactly one whole version must come out. If an
    // unclear leftover keeps the record, the state that was opened must still be verified as
    // wholly old or wholly new; an unreadable/mixed state may not be shown as a project.
    assert!(opened, "{ctx}: the recovered project must open, status: {status}");
    let journal_after = std::fs::read(fsutil::save_journal_path(target)).ok();
    if let Some(after) = journal_after.as_deref() {
        assert_eq!(after, journal_bytes.as_deref().expect("the old record"), "{ctx}: recovery rewrote the record instead of settling it");
        assert!(
            matches!(
                fsutil::inspect_interrupted_save(target),
                fsutil::SaveInspection::Complete | fsutil::SaveInspection::OldStateInPlace
            ),
            "{ctx}: a retained record must describe a verified readable state"
        );
        assert_journal_copies(&post, after, &all_refs, ctx);
    }
    let matches_old = old.is_some_and(|a| same_regular(&post, a, ignore));
    let matches_b = same_regular(&post, &refs.b, ignore);
    let matches_c = same_regular(&post, &refs.c, ignore);
    let count = matches_old as u8 + matches_b as u8 + matches_c as u8;
    assert_eq!(count, 1, "{ctx}: the folder is not exactly one whole version (old={matches_old}, new={matches_b}, second={matches_c})");
    let (want_passes, version) = if matches_b {
        (refs.b_passes, 2)
    } else if matches_c {
        (2, 3)
    } else {
        (refs.a_passes, 1)
    };
    assert_eq!(pass_count, want_passes, "{ctx}: every pass of version {version} is there");
    assert_leftovers_intact(&post, &all_refs, ignore, ctx);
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

/// The stop matrix: every file operation of the save, hard links and without, for every
/// scenario; after each stop the project is opened like the app does.
#[test]
fn interrupted_save_at_every_file_operation_opens_as_one_whole_version() {
    if std::env::var("SCANCRAFT_SAVE_RECOVERY_CHILD").is_ok() {
        return;
    }
    for scenario in ["overwrite", "first", "saveas", "addpass", "removeout", "sameproject"] {
        for links in [true, false] {
            run_stop_matrix(scenario, links);
        }
    }
}

fn run_stop_matrix(scenario: &str, links: bool) {
    let root = temp_dir(&format!("save-recovery-{scenario}-{}", if links { "links" } else { "nolinks" }));
    let refs = build_refs(&root, scenario);
    let ignore = user_file_names();
    let mut n = 0u64;
    loop {
        let case = root.join(format!("case-{n}"));
        std::fs::create_dir_all(&case).expect("the case folder");
        let (code, out) = run_child(&case, 1, scenario, n, links);
        let target = case.join("Part");
        let ctx = format!("{scenario} links={links} stop={n}");
        match code {
            EXIT_STOPPED => {
                check_consistent(&target, scenario, &refs, &ignore, &ctx);
                n += 1;
            }
            0 => {
                // The save completed: the folder is exactly the new version, no record, no leftovers.
                let snap = snapshot(&target);
                assert_same_regular(&snap, &refs.b, &ignore, &format!("{ctx} completed"));
                assert_no_leftovers(&snap, &ignore, &format!("{ctx} completed"));
                assert!(!fsutil::save_journal_path(&target).exists() && !fsutil::save_done_path(&target).exists(), "{ctx}: record gone");
                assert_user_files_intact(&snap, &ctx);
                eprintln!("{scenario} links={links}: {} stop points checked", n);
                break;
            }
            other => panic!("{ctx}: unexpected child exit {other}\n{out}"),
        }
        assert!(n < 600, "{scenario} links={links}: no completion after {n} stops");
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
    for scenario in ["overwrite", "first", "saveas", "addpass", "removeout", "sameproject"] {
        for links in [true, false] {
            run_fail_matrix(scenario, links);
        }
    }
}

fn run_fail_matrix(scenario: &str, links: bool) {
    let root = temp_dir(&format!("save-fail-{scenario}-{}", if links { "links" } else { "nolinks" }));
    let refs = build_refs(&root, scenario);
    let ignore = user_file_names();
    let work = root.join("work");
    let target = work.join("Part");
    let source = work.join("Source");
    let previous: Option<&Path> = (scenario == "saveas").then_some(source.as_path());
    let reset = |target: &Path, source: &Path| {
        let _ = std::fs::remove_dir_all(target);
        let _ = std::fs::remove_dir_all(source);
        match scenario {
            "overwrite" | "addpass" | "removeout" | "sameproject" => {
                app_style_save(target, &base_project(scenario), None).expect("the base state saves")
            }
            "saveas" => app_style_save(source, &base_project(scenario), None).expect("the source saves"),
            "first" => {}
            other => panic!("unknown scenario {other}"),
        }
        create_user_files(target);
    };
    // How many file operations the save of B over the base state makes.
    reset(&target, &source);
    fsutil::block_replacing(None, !links);
    fsutil::arm_op_hook(None, false);
    app_style_save(&target, &b_project(scenario), previous).expect("the probe save works");
    let total = fsutil::op_count();
    fsutil::arm_op_hook(None, false);
    fsutil::block_replacing(None, false);
    assert!(total > 10, "{scenario}: only {total} operations counted");
    for m in 0..total + 2 {
        reset(&target, &source);
        fsutil::block_replacing(None, !links);
        fsutil::arm_op_hook(Some(m), false);
        let r1 = app_style_save(&target, &b_project(scenario), previous);
        // Save again, also with a failing operation.
        fsutil::arm_op_hook(Some(m), false);
        let r2 = app_style_save(&target, &b_project(scenario), previous);
        fsutil::arm_op_hook(None, false);
        fsutil::block_replacing(None, false);
        let ctx = format!("{scenario} links={links} fail={m} (first save {}, second {})", r1.is_ok(), r2.is_ok());
        check_consistent(&target, scenario, &refs, &ignore, &ctx);
        // Save again, cleanly. If an earlier interrupted write left a staged or old copy, the
        // save must refuse rather than truncate it; that is a successful safety outcome, not a
        // reason to delete the copy to make this test pass.
        let r3 = app_style_save(&target, &b_project(scenario), previous);
        let final_snap = snapshot(&target);
        match r3 {
            Ok(()) => {
                assert_same_regular(&final_snap, &refs.b, &ignore, &ctx);
                assert_no_leftovers(&final_snap, &ignore, &ctx);
                assert!(!fsutil::save_journal_path(&target).exists() && !fsutil::save_done_path(&target).exists(), "{ctx}: record gone");
            }
            Err(e) => {
                assert!(
                    e.contains("still there from an earlier interrupted save") || e.contains("record of the save before"),
                    "{ctx}: an unexpected clean-save failure: {e}"
                );
                assert_user_files_intact(&final_snap, &ctx);
                let mut all: Vec<&[(String, Vec<u8>)]> = vec![&refs.b];
                if let Some(a) = refs.a.as_ref() {
                    all.push(a);
                }
                assert_leftovers_intact(&final_snap, &all, &ignore, &ctx);
            }
        }
        assert_user_files_intact(&final_snap, &ctx);
    }
    eprintln!("{scenario} links={links}: {} fail points checked", total + 2);
    let _ = std::fs::remove_dir_all(&root);
}

/// Two interrupted saves in a row: after every stop of the first save, a second save runs (what
/// the app does before it: recover, refuse while the record is there) and is stopped too. The
/// opened project must still be one whole version, and nothing may be destroyed.
#[test]
fn two_interrupted_saves_in_a_row_stay_one_whole_version() {
    if std::env::var("SCANCRAFT_SAVE_RECOVERY_CHILD").is_ok() {
        return;
    }
    for links in [true, false] {
        let root = temp_dir(&format!("save-recovery-twice-{}", if links { "links" } else { "nolinks" }));
        let refs = build_refs(&root, "overwrite");
        let ignore = user_file_names();
        // Every stop point of the first save, then the second save stopped at its first operation.
        let mut late: Vec<u64> = Vec::new();
        let mut n1 = 0u64;
        loop {
            let case = root.join(format!("a-{n1}"));
            std::fs::create_dir_all(&case).expect("the case folder");
            let (code, out) = run_child(&case, 1, "overwrite", n1, links);
            let target = case.join("Part");
            if code == 0 {
                break;
            }
            assert_eq!(code, EXIT_STOPPED, "links={links} n1={n1}: {out}");
            let snap = snapshot(&target);
            let b_project_file = refs.b.iter().find(|(rel, _)| rel == "Part.scancraft").map(|(_, bytes)| bytes.clone());
            if b_project_file.is_some_and(|b| snap.iter().any(|(rel, bytes)| rel == "Part.scancraft" && *bytes == b)) {
                late.push(n1);
            }
            let (code2, out2) = run_child(&case, 2, "overwrite", 0, links);
            assert!(
                matches!(code2, 0 | EXIT_REFUSED | EXIT_FAILED | EXIT_STOPPED),
                "links={links} n1={n1}: second save exit {code2}\n{out2}"
            );
            check_consistent(&target, "overwrite", &refs, &ignore, &format!("links={links} n1={n1} second=0 exit={code2}"));
            n1 += 1;
            assert!(n1 < 600, "links={links}: no completion after {n1} stops");
        }
        // Where the first save had already replaced the project file, stop the second save everywhere.
        for n1 in late.iter().take(2) {
            let mut m = 0u64;
            loop {
                let case = root.join(format!("b-{n1}-{m}"));
                std::fs::create_dir_all(&case).expect("the case folder");
                let (code1, out1) = run_child(&case, 1, "overwrite", *n1, links);
                assert_eq!(code1, EXIT_STOPPED, "links={links} n1={n1}: {out1}");
                let target = case.join("Part");
                let (code2, out2) = run_child(&case, 2, "overwrite", m, links);
                let ctx = format!("links={links} n1={n1} m={m} exit={code2}");
                if code2 == 0 {
                    let snap = snapshot(&target);
                    assert_same_regular(&snap, &refs.c, &ignore, &format!("{ctx} completed"));
                    assert_no_leftovers(&snap, &ignore, &ctx);
                    assert_user_files_intact(&snap, &ctx);
                    break;
                }
                assert!(matches!(code2, EXIT_REFUSED | EXIT_FAILED | EXIT_STOPPED), "{ctx}: {out2}");
                check_consistent(&target, "overwrite", &refs, &ignore, &ctx);
                m += 1;
                assert!(m < 600, "links={links} n1={n1}: no completion after {m} stops");
            }
        }
        eprintln!("links={links}: two-in-a-row checked over {} first-save stops, {} late ones in depth", n1, late.len().min(2));
        let _ = std::fs::remove_dir_all(&root);
    }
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

/// A read-only open changes nothing on the disk: it reads the old state where that lies in
/// place and says so, refuses a mixed one with an explanation, and leaves a completed save's
/// leftovers where they are.
#[test]
fn a_read_only_open_changes_nothing_and_says_what_it_found() {
    if std::env::var("SCANCRAFT_SAVE_RECOVERY_CHILD").is_ok() {
        return;
    }
    let root = temp_dir("save-recovery-readonly");
    let refs = build_refs(&root, "overwrite");
    let target = root.join("ro/Part");
    let a = refs.a.as_ref().expect("an old version");
    let project_rel = "Part.scancraft";
    let hash_of = |snap: &[(String, Vec<u8>)], rel: &str| -> String {
        let dir = root.join("hash");
        std::fs::create_dir_all(&dir).expect("the hash folder");
        let path = dir.join(rel.replace('/', "_"));
        std::fs::write(&path, &snap.iter().find(|(r, _)| r == rel).expect("the project file").1).expect("the bytes");
        fsutil::sha256_file(&path).expect("the hash")
    };
    let old_hash = hash_of(a, project_rel);
    let new_hash = hash_of(&refs.b, project_rel);
    let write_record = |target: &Path, files: &[(&str, bool)]| {
        let journal = fsutil::SaveJournal {
            format: 1,
            save_id: "read-only-test".into(),
            owner: scancraft_io::lock::Owner::this_process(),
            project: project_rel.into(),
            project_old_sha256: Some(old_hash.clone()),
            project_new_sha256: new_hash.clone(),
            files: files
                .iter()
                .map(|(path, had_old)| fsutil::JournalFile {
                    path: (*path).into(),
                    had_old: *had_old,
                    optional: false,
                    old_sha256: (*had_old).then(|| hash_of(a, path)),
                    new_sha256: Some(hash_of(&refs.b, path)),
                })
                .collect(),
            removals: Vec::new(),
        };
        std::fs::write(fsutil::save_journal_path(target), serde_json::to_vec(&journal).expect("the record")).expect("the record file");
    };
    let all_files: Vec<(&str, bool)> = a.iter().map(|(rel, _)| (rel.as_str(), true)).collect();
    let foreign_lock = |target: &Path| {
        let owner = scancraft_io::lock::Owner {
            app: "ScanCraft 0.4.0".into(),
            pid: 999_999,
            host: "other-pc".into(),
            process_started_ms: None,
            since: 0,
            token: "foreign".into(),
        };
        std::fs::write(target.join(".scancraft.lock"), serde_json::to_vec_pretty(&owner).expect("the lock")).expect("the lock file");
    };
    // Case 1: the record is there, the old state lies in place (stopped before the first replace).
    app_style_save(&target, &base_project("overwrite"), None).expect("the old state saves");
    create_user_files(&target);
    write_record(&target, &all_files);
    assert!(matches!(fsutil::inspect_interrupted_save(&target), fsutil::SaveInspection::OldStateInPlace));
    foreign_lock(&target);
    let before = snapshot(&target);
    let mut app = open_read_only_like_app(&target);
    assert!(!app.passes.is_empty(), "the old state opens read-only: {}", app.status);
    assert_eq!(app.passes.len(), refs.a_passes, "every old pass is there");
    assert_eq!(snapshot(&target), before, "case 1: nothing on disk changed");
    app.shutdown();
    // Case 2: the old state is split between the files and their old copies — refused, not shown as a mix.
    let _ = std::fs::remove_dir_all(&target);
    app_style_save(&target, &base_project("overwrite"), None).expect("the old state saves");
    create_user_files(&target);
    write_record(&target, &all_files);
    // pass-1's keyframes were replaced (new in place, old beside), the project file is still old.
    let b_keyframes = refs.b.iter().find(|(rel, _)| rel == "pass-1/keyframes.bin").expect("B's keyframes").1.clone();
    let a_keyframes = a.iter().find(|(rel, _)| rel == "pass-1/keyframes.bin").expect("A's keyframes").1.clone();
    std::fs::write(target.join("pass-1/keyframes.bin"), &b_keyframes).expect("the new keyframes");
    std::fs::write(target.join("pass-1/keyframes.bin.old.tmp"), &a_keyframes).expect("the old copy");
    std::fs::write(target.join("Part.scancraft.save.tmp"), &refs.b.iter().find(|(rel, _)| rel == project_rel).expect("B's project file").1).expect("the staged project file");
    assert!(matches!(fsutil::inspect_interrupted_save(&target), fsutil::SaveInspection::Mixed));
    foreign_lock(&target);
    let before = snapshot(&target);
    let mut app = open_read_only_like_app(&target);
    assert!(app.passes.is_empty(), "a mixed state is not shown as a project");
    assert!(app.status.contains("read-only") || app.status.contains("interrupted"), "the refusal says why: {}", app.status);
    assert_eq!(snapshot(&target), before, "case 2: nothing on disk changed");
    app.shutdown();
    // Case 3: the save had completed; its leftover old copy stays, the new state opens.
    let _ = std::fs::remove_dir_all(&target);
    std::fs::create_dir_all(&target).expect("the folder");
    for (rel, bytes) in &refs.b {
        let path = target.join(rel);
        std::fs::create_dir_all(path.parent().expect("a parent")).expect("the folder");
        std::fs::write(path, bytes).expect("the file");
    }
    create_user_files(&target);
    write_record(&target, &all_files);
    std::fs::write(fsutil::save_done_path(&target), b"read-only-test").expect("the done mark");
    std::fs::write(target.join("pass-1/keyframes.bin.old.tmp"), &a_keyframes).expect("the leftover old copy");
    assert!(matches!(fsutil::inspect_interrupted_save(&target), fsutil::SaveInspection::Complete));
    foreign_lock(&target);
    let before = snapshot(&target);
    let mut app = open_read_only_like_app(&target);
    assert_eq!(app.passes.len(), refs.b_passes, "the new state opens read-only: {}", app.status);
    assert_eq!(snapshot(&target), before, "case 3: nothing on disk changed (the leftover stays)");
    app.shutdown();
    let _ = std::fs::remove_dir_all(&root);
}

/// Save folders (`.scancraft-save-*` and set-aside `unfinished-save-*`) are not project files:
/// comparisons of a folder's content ignore them. (On a branch without save folders this filter
/// matches nothing.)
fn is_save_folder_rel(rel: &str) -> bool {
    let first = rel.split('/').next().unwrap_or(rel);
    first.starts_with(".scancraft-save-") || first.starts_with("unfinished-save-")
}

/// The project files of a snapshot: no lock, no save folders, no user files.
fn project_files<'a>(snap: &'a [(String, Vec<u8>)], ignore: &[&str]) -> Vec<(&'a str, &'a [u8])> {
    snap.iter()
        .filter(|(rel, _)| !is_save_folder_rel(rel) && rel != ".scancraft.lock" && !ignore.contains(&rel.as_str()))
        .map(|(rel, bytes)| (rel.as_str(), bytes.as_slice()))
        .collect()
}

/// The fault this redesign fixes (docs/reports/2026-12-26-save-memory.md): a save that fails while
/// writing its files leaves staged files behind, and every later save of the project is refused
/// until the user finds and deletes files by hand. This test states the requirement — a user must
/// always be able to save again — and fails on the branch that has the fault.
#[test]
fn save_again_after_a_full_drive_works_without_deleting_anything() {
    if std::env::var("SCANCRAFT_SAVE_RECOVERY_CHILD").is_ok() {
        return;
    }
    let root = temp_dir("save-again-after-full-drive");
    let target = root.join("Part");
    app_style_save(&target, &base_project("overwrite"), None).expect("the base state saves");
    create_user_files(&target);
    // The drive fills up while the new save is writing its files.
    fsutil::fail_writes_after(Some(2_000));
    let failed = app_style_save(&target, &b_project("overwrite"), None);
    fsutil::fail_writes_after(None);
    assert!(failed.is_err(), "the save must fail on a full drive");
    // The user makes room and saves again. This must succeed — no deleting files by hand.
    let again = app_style_save(&target, &b_project("overwrite"), None);
    assert!(
        again.is_ok(),
        "saving again after room was made must succeed, not be refused; got: {:?}",
        again.err()
    );
    let refs = build_refs(&root, "overwrite");
    let snap = snapshot(&target);
    let ignore = user_file_names();
    assert_eq!(
        project_files(&snap, &ignore),
        project_files(&refs.b, &ignore),
        "the save after room was made must leave exactly the new version"
    );
    assert_user_files_intact(&snap, "the save after room was made");
    let _ = std::fs::remove_dir_all(&root);
}

/// The same requirement for a save killed while writing its files (power loss, the app killed):
/// the next save must succeed. The kill runs in a child process, stopped on the spot by the hook
/// early in the save, while its files are being written.
#[test]
fn save_again_after_a_save_killed_while_writing_works() {
    if std::env::var("SCANCRAFT_SAVE_RECOVERY_CHILD").is_ok() {
        return;
    }
    let root = temp_dir("save-again-after-killed-write");
    let case = root.join("case");
    std::fs::create_dir_all(&case).expect("the case folder");
    let (code, out) = run_child(&case, 1, "overwrite", 3, true);
    assert_eq!(code, EXIT_STOPPED, "the child must be killed while writing: {out}");
    let target = case.join("Part");
    let again = app_style_save(&target, &b_project("overwrite"), None);
    assert!(
        again.is_ok(),
        "saving again after a killed write must succeed, not be refused; got: {:?}",
        again.err()
    );
    let refs = build_refs(&root, "overwrite");
    let snap = snapshot(&target);
    let ignore = user_file_names();
    assert_eq!(
        project_files(&snap, &ignore),
        project_files(&refs.b, &ignore),
        "the save after the killed write must leave exactly the new version"
    );
    assert_user_files_intact(&snap, "the save after the killed write");
    let _ = std::fs::remove_dir_all(&root);
}
