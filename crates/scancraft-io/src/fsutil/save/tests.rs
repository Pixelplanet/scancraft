    //! The rules of the save, each pinned by a test that fails when its rule is switched off
    //! (`docs/reports/2026-12-26-save-memory.md` lists the rules and the review findings).

    use super::*;
    use crate::fsutil::{arm_op_hook, arm_second_op_hook, atomic_write, block_replacing, op_count, remove_after};
    use std::collections::BTreeMap;
    use std::process::Command;
    use std::sync::atomic::{AtomicU64, Ordering};

    const PROJECT: &str = "Part.scancraft";

    static TEMP_N: AtomicU64 = AtomicU64::new(0);

    fn temp(name: &str) -> PathBuf {
        let n = TEMP_N.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!("scancraft-save-{}-{}-{}", name, std::process::id(), n));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn old_files() -> Vec<(&'static str, &'static [u8])> {
        vec![
            (PROJECT, b"old project file"),
            ("pass-1/keyframes.bin", b"old keyframes"),
            ("pass-1/views.bin", b"old views"),
        ]
    }

    fn new_files() -> Vec<(&'static str, &'static [u8])> {
        vec![
            (PROJECT, b"new project file v2"),
            ("pass-1/keyframes.bin", b"new keyframes!!"),
            ("pass-1/views.bin", b"new views!!"),
        ]
    }

    fn write_files(root: &Path, files: &[(&str, &[u8])]) {
        for (rel, bytes) in files {
            let path = root.join(rel);
            fs::create_dir_all(path.parent().unwrap()).unwrap();
            fs::write(path, bytes).unwrap();
        }
    }

    fn expected(files: &[(&str, &[u8])]) -> BTreeMap<String, Vec<u8>> {
        files.iter().map(|(rel, bytes)| (rel.to_string(), bytes.to_vec())).collect()
    }

    /// Every file under `root` but the save folders, as relative path -> content.
    fn snapshot(root: &Path) -> BTreeMap<String, Vec<u8>> {
        fn walk(root: &Path, dir: &Path, out: &mut BTreeMap<String, Vec<u8>>) {
            for entry in fs::read_dir(dir).unwrap().flatten() {
                let path = entry.path();
                let name = entry.file_name().to_string_lossy().into_owned();
                if path.is_dir() {
                    if name.starts_with(SAVE_FOLDER_PREFIX) || name.starts_with(SET_ASIDE_PREFIX) {
                        continue;
                    }
                    walk(root, &path, out);
                } else if path.is_file() {
                    out.insert(rel_string(path.strip_prefix(root).unwrap()), fs::read(&path).unwrap());
                }
            }
        }
        let mut out = BTreeMap::new();
        walk(root, root, &mut out);
        out
    }

    /// The names of save or set-aside folders in `root`.
    fn save_folder_entries(root: &Path) -> Vec<String> {
        let mut names: Vec<String> = fs::read_dir(root)
            .unwrap()
            .flatten()
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .filter(|n| n.starts_with(SAVE_FOLDER_PREFIX) || n.starts_with(SET_ASIDE_PREFIX))
            .collect();
        names.sort();
        names
    }

    /// One save of `new_files()` over the current state of `root`.
    fn save_new(root: &Path) -> Result<((), Vec<String>), String> {
        save_set(root, || Ok(PROJECT.to_string()), || {
            for (rel, bytes) in new_files() {
                atomic_write(&root.join(rel), bytes).map_err(|e| e.to_string())?;
            }
            Ok(())
        })
    }

    /// How many operation boundaries one clean save has (the matrices sweep all of them).
    fn clean_save_ops() -> u64 {
        let root = temp("count");
        write_files(&root, &old_files());
        arm_op_hook(None, false);
        save_new(&root).unwrap();
        let total = op_count();
        arm_op_hook(None, false);
        let _ = fs::remove_dir_all(&root);
        assert!(total > 20, "a save has many operations, got {total}");
        total
    }

    /// Builds a crashed-save state over the current disk state and returns the save folder.
    fn crashed_save(root: &Path) -> PathBuf {
        interrupted_save_for_test(root, PROJECT, &new_files(), &[])
    }

    /// Rule 3: an error at every operation while the program runs leaves the disk byte for byte
    /// the old one (or, when the error hit the clean-up after a finished swap, the new one), leaves
    /// nothing over, and the next save works.
    #[test]
    fn an_error_at_every_operation_leaves_the_disk_byte_for_byte_the_old_one_and_the_next_save_works() {
        let total = clean_save_ops();
        let mut errors = 0;
        let mut cleanups = 0;
        for at in 0..total {
            let root = temp(&format!("err-{at}"));
            write_files(&root, &old_files());
            let before = snapshot(&root);
            arm_op_hook(Some(at), false);
            let result = save_new(&root);
            arm_op_hook(None, false);
            match result {
                Err(e) => {
                    errors += 1;
                    assert_eq!(snapshot(&root), before, "operation {at}: the disk is not byte for byte the old one ({e})");
                    assert!(
                        save_folder_entries(&root).is_empty(),
                        "operation {at}: left over: {:?} ({e})",
                        save_folder_entries(&root)
                    );
                }
                Ok(((), notices)) => {
                    // The error hit the clean-up after the swap had finished: the save is complete.
                    cleanups += 1;
                    assert_eq!(snapshot(&root), expected(&new_files()), "operation {at}: the disk is not the new one ({notices:?})");
                    assert!(
                        save_folder_entries(&root).is_empty(),
                        "operation {at}: left over: {:?} ({notices:?})",
                        save_folder_entries(&root)
                    );
                }
            }
            // The next save works.
            save_new(&root).unwrap_or_else(|e| panic!("operation {at}: the next save failed: {e}"));
            assert_eq!(snapshot(&root), expected(&new_files()), "operation {at}: the next save did not produce the new state");
            let _ = fs::remove_dir_all(&root);
        }
        assert!(errors > 0, "no operation failed the save");
        assert!(cleanups > 0, "no operation hit the clean-up after a finished swap");
    }

    /// Child entry of the kill matrix: with `SCANCRAFT_SAVE_KILL_DIR` and `SCANCRAFT_SAVE_KILL_AT`
    /// set, runs one save on that folder with the stop hook armed at that operation (the process
    /// exits 86 there, as a killed save). Exits 42 when the save completed (the operation index was
    /// beyond the last one) and 43 when it failed. Does nothing in a normal test run.
    #[test]
    fn kill_child_entry() {
        let Ok(dir) = std::env::var("SCANCRAFT_SAVE_KILL_DIR") else { return };
        let at: u64 = std::env::var("SCANCRAFT_SAVE_KILL_AT").expect("SCANCRAFT_SAVE_KILL_AT").parse().expect("a number");
        let root = PathBuf::from(dir);
        arm_op_hook(Some(at), true);
        match save_new(&root) {
            Ok(_) => std::process::exit(42),
            Err(e) => {
                eprintln!("the save failed instead of being killed at operation {at}: {e}");
                std::process::exit(43);
            }
        }
    }

    /// A save stopped at every operation by a killed process, then opened: wholly old or wholly
    /// new, never mixed. The project file is never new while another file is still old (it is
    /// swapped last), and a record, where one exists, names it last.
    #[test]
    fn a_save_killed_at_every_operation_then_opened_is_wholly_old_or_wholly_new_never_mixed() {
        let total = clean_save_ops();
        let exe = std::env::current_exe().unwrap();
        for at in 0..total {
            let root = temp(&format!("kill-{at}"));
            write_files(&root, &old_files());
            let status = Command::new(&exe)
                .args(["--exact", "fsutil::save::tests::kill_child_entry", "--nocapture", "--test-threads=1"])
                .env("SCANCRAFT_SAVE_KILL_DIR", &root)
                .env("SCANCRAFT_SAVE_KILL_AT", at.to_string())
                .status()
                .expect("the child runs");
            match status.code() {
                Some(86) => {}
                Some(42) => panic!("operation {at}: the child was not killed (fewer operations than the {total} counted)"),
                Some(43) => panic!("operation {at}: the child's save failed instead of being killed"),
                other => panic!("operation {at}: unexpected exit status {other:?}"),
            }
            // Before the open: the project file is never new while the project is mixed.
            let project_new = fs::read(root.join(PROJECT)).map(|b| b == b"new project file v2").unwrap_or(false);
            if project_new {
                assert_eq!(snapshot(&root), expected(&new_files()), "operation {at}: the project file is new but the project is mixed");
            }
            for name in save_folder_entries(&root) {
                if let Ok(bytes) = fs::read(root.join(&name).join(COMMIT_FILE)) {
                    let record: CommitRecord = serde_json::from_slice(&bytes).expect("the record parses");
                    assert_eq!(
                        record.files.last().map(|f| f.path.as_str()),
                        Some(PROJECT),
                        "operation {at}: the project file is not last in the record"
                    );
                }
            }
            // Open: the settle sorts the state out, never refuses, never leaves a mix.
            let settled = settle_save_folders(&root);
            assert!(settled.refused.is_none(), "operation {at}: the open refused: {:?}", settled.refused);
            let after = snapshot(&root);
            assert!(
                after == expected(&old_files()) || after == expected(&new_files()),
                "operation {at}: a mixed project after the open"
            );
            // Saving works again from then on.
            save_new(&root).unwrap_or_else(|e| panic!("operation {at}: the next save failed: {e}"));
            assert_eq!(snapshot(&root), expected(&new_files()), "operation {at}");
            let _ = fs::remove_dir_all(&root);
        }
    }

    /// The same error matrix with a second error while going back: the record is kept (the state
    /// after a crash), and the open sorts it out — wholly old or wholly new, never mixed, never
    /// refused; saving works again from then on.
    #[test]
    fn a_second_error_while_going_back_then_open_is_wholly_old_or_wholly_new() {
        let total = clean_save_ops();
        let mut put_back_failed = 0;
        for at in 0..total {
            for after in 1..=10u64 {
                let root = temp(&format!("err2-{at}-{after}"));
                write_files(&root, &old_files());
                let before = snapshot(&root);
                arm_op_hook(Some(at), false);
                arm_second_op_hook(Some(after));
                let result = save_new(&root);
                arm_op_hook(None, false);
                arm_second_op_hook(None);
                match result {
                    Ok(_) => {
                        assert_eq!(snapshot(&root), expected(&new_files()), "op {at}+{after}: not the new state");
                        assert!(save_folder_entries(&root).is_empty(), "op {at}+{after}: left over: {:?}", save_folder_entries(&root));
                    }
                    Err(e) if e.contains("putting the old files back also failed") => {
                        put_back_failed += 1;
                        // The record was kept: the open must sort the state out.
                        let settled = settle_save_folders(&root);
                        assert!(settled.refused.is_none(), "op {at}+{after}: the open refused: {:?}", settled.refused);
                        let snap = snapshot(&root);
                        assert!(
                            snap == before || snap == expected(&new_files()),
                            "op {at}+{after}: a mixed project after the open ({e})"
                        );
                    }
                    Err(e) => {
                        assert_eq!(snapshot(&root), before, "op {at}+{after}: the disk is not byte for byte the old one ({e})");
                        assert!(
                            save_folder_entries(&root).is_empty(),
                            "op {at}+{after}: left over: {:?} ({e})",
                            save_folder_entries(&root)
                        );
                    }
                }
                // Saving works again from then on.
                save_new(&root).unwrap_or_else(|e| panic!("op {at}+{after}: the next save failed: {e}"));
                assert_eq!(snapshot(&root), expected(&new_files()), "op {at}+{after}");
                let _ = fs::remove_dir_all(&root);
            }
        }
        assert!(put_back_failed > 0, "no run hit a second error while going back");
    }

    /// Rule 4, finish: a crashed save whose staged files are all whole is finished by the open.
    #[test]
    fn a_crashed_save_is_finished_when_every_staged_file_is_whole() {
        let root = temp("finish");
        write_files(&root, &old_files());
        crashed_save(&root);
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(snapshot(&root), expected(&new_files()), "finished: the new state is in place");
        assert!(
            settled.notices.iter().any(|n| n.contains("interrupted and has been finished")),
            "{:?}",
            settled.notices
        );
        assert!(save_folder_entries(&root).is_empty(), "the folder is gone: {:?}", save_folder_entries(&root));
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule 4, put back: a staged file lost or short makes finishing impossible; with every old
    /// file in place the open puts the save back.
    #[test]
    fn a_crashed_save_is_put_back_when_a_staged_file_is_lost_or_short() {
        for how in ["lost", "short"] {
            let root = temp(&format!("goback-{how}"));
            write_files(&root, &old_files());
            let dir = crashed_save(&root);
            let staged = dir.join("pass-1/views.bin");
            if how == "lost" {
                fs::remove_file(&staged).unwrap();
            } else {
                fs::write(&staged, b"new").unwrap(); // truncated
            }
            let settled = settle_save_folders(&root);
            assert!(settled.refused.is_none(), "{how}: {:?}", settled.refused);
            assert_eq!(snapshot(&root), expected(&old_files()), "{how}: put back to the old state");
            assert!(settled.notices.iter().any(|n| n.contains("put back")), "{how}: {:?}", settled.notices);
            assert!(save_folder_entries(&root).is_empty(), "{how}: {:?}", save_folder_entries(&root));
            // Saving works again.
            save_new(&root).unwrap_or_else(|e| panic!("{how}: the next save failed: {e}"));
            assert_eq!(snapshot(&root), expected(&new_files()), "{how}");
            let _ = fs::remove_dir_all(&root);
        }
    }

    /// A crash between the two renames of one file (the old file in the save folder's `old/`
    /// area, the new one not yet in place): finished when every staged file is whole, put back
    /// when one is lost.
    #[test]
    fn a_crash_between_the_two_renames_is_finished_or_put_back() {
        for decision in ["finish", "goback"] {
            let root = temp(&format!("half-{decision}"));
            write_files(&root, &old_files());
            let dir = crashed_save(&root);
            let rel = "pass-1/keyframes.bin";
            fs::create_dir_all(dir.join("old/pass-1")).unwrap();
            fs::rename(root.join(rel), dir.join("old").join(rel)).unwrap();
            if decision == "goback" {
                fs::remove_file(dir.join("pass-1/views.bin")).unwrap();
            }
            let settled = settle_save_folders(&root);
            assert!(settled.refused.is_none(), "{decision}: {:?}", settled.refused);
            let want = if decision == "finish" { expected(&new_files()) } else { expected(&old_files()) };
            assert_eq!(snapshot(&root), want, "{decision}");
            assert!(save_folder_entries(&root).is_empty(), "{decision}: {:?}", save_folder_entries(&root));
            let _ = fs::remove_dir_all(&root);
        }
    }

    /// Rule 4, held file (F3): the settle refuses with "… is used by another program; try again"
    /// and changes nothing else; released, the next try starts again from the record.
    #[test]
    fn a_held_file_during_the_settle_refuses_with_try_again_and_changes_nothing() {
        let root = temp("held");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        // Half swap of the first file, so the settle has to move files.
        let rel = "pass-1/keyframes.bin";
        fs::create_dir_all(dir.join("old/pass-1")).unwrap();
        fs::rename(root.join(rel), dir.join("old").join(rel)).unwrap();
        fs::rename(dir.join(rel), root.join(rel)).unwrap();
        let held = root.join("pass-1/views.bin");
        block_replacing(Some(&held));
        let settled = settle_save_folders(&root);
        block_replacing(None);
        let refused = settled.refused.expect("a held file refuses the settle");
        assert!(refused.contains("is used by another program; try again"), "{refused}");
        assert!(refused.contains("views.bin"), "{refused}");
        // Nothing else changed: the half-swapped state is exactly as it was.
        assert_eq!(fs::read(root.join("pass-1/keyframes.bin")).unwrap(), b"new keyframes!!");
        assert_eq!(fs::read(root.join("pass-1/views.bin")).unwrap(), b"old views");
        assert_eq!(fs::read(root.join(PROJECT)).unwrap(), b"old project file");
        // Released: the next try starts again from the record and finishes.
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(snapshot(&root), expected(&new_files()));
        let _ = fs::remove_dir_all(&root);
    }

    /// The read-only look (F3, read-only arm): a whole old or new state opens with a notice, a
    /// mix refuses with one plain sentence; it never writes.
    #[test]
    fn a_read_only_open_certifies_a_whole_state_and_refuses_a_mix() {
        let root = temp("readonly");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        match inspect_save_folders_read_only(&root) {
            ReadOnlySave::OpenWithNotice(n) => assert!(n.contains("before it replaced any file"), "{n}"),
            other => panic!("expected a whole old state, got {other:?}"),
        }
        // Half swap one file: mixed.
        let rel = "pass-1/keyframes.bin";
        fs::create_dir_all(dir.join("old/pass-1")).unwrap();
        fs::rename(root.join(rel), dir.join("old").join(rel)).unwrap();
        fs::rename(dir.join(rel), root.join(rel)).unwrap();
        match inspect_save_folders_read_only(&root) {
            ReadOnlySave::Refuse(n) => assert!(n.contains("partly in place"), "{n}"),
            other => panic!("expected a refusal for the mix, got {other:?}"),
        }
        // Finish the swap by hand: wholly new.
        for rel in ["pass-1/views.bin", PROJECT] {
            let old = dir.join("old").join(rel);
            fs::create_dir_all(old.parent().unwrap()).unwrap();
            fs::rename(root.join(rel), &old).unwrap();
            fs::rename(dir.join(rel), root.join(rel)).unwrap();
        }
        match inspect_save_folders_read_only(&root) {
            ReadOnlySave::OpenWithNotice(n) => assert!(n.contains("complete"), "{n}"),
            other => panic!("expected a whole new state, got {other:?}"),
        }
        // It wrote nothing: the record and the save folder are still there.
        assert!(dir.join(COMMIT_FILE).is_file(), "the read-only look wrote nothing");
        let _ = fs::remove_dir_all(&root);
    }

    /// F11: a remote owner counts as running for the read-only look and for an open without the
    /// lock, and as ended once this process holds the project lock (the old "the lock file names
    /// the owner" rule could never match and is gone).
    #[test]
    fn a_remote_owner_is_running_read_only_and_ended_under_the_project_lock() {
        let root = temp("remote");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        let record_path = dir.join(COMMIT_FILE);
        let mut record: CommitRecord = serde_json::from_slice(&fs::read(&record_path).unwrap()).unwrap();
        record.owner.host = "OTHER-PC".to_string();
        record.owner.pid = 60999;
        fs::write(&record_path, serde_json::to_vec(&record).unwrap()).unwrap();

        match inspect_save_folders_read_only(&root) {
            ReadOnlySave::Refuse(n) => assert!(n.contains("may still be saving"), "{n}"),
            other => panic!("read-only must refuse a remote owner, got {other:?}"),
        }
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_some(), "without the lock a remote owner may still be running");
        assert_eq!(snapshot(&root), expected(&old_files()), "nothing was touched");

        let lock = crate::lock::LockFile::lock_project(&root).expect("the project lock");
        let settled = settle_save_folders(&root);
        assert!(
            settled.refused.is_none(),
            "under the lock the remote save counts as ended: {:?}",
            settled.refused
        );
        drop(lock);
        assert_eq!(snapshot(&root), expected(&new_files()), "finished under the lock");
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule 5 (F2): when neither finishing nor putting back is possible, the folder is set aside
    /// with the one sentence, the open never refuses, and saving works again.
    #[test]
    fn f2_a_lost_staged_file_is_put_back_or_set_aside_and_never_blocks_saving() {
        // (a) Staged file lost, old files intact: put back.
        let root = temp("f2a");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        fs::remove_file(dir.join("pass-1/views.bin")).unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "never refuses: {:?}", settled.refused);
        assert_eq!(snapshot(&root), expected(&old_files()), "put back to the old state");
        assert!(settled.notices.iter().any(|n| n.contains("put back")), "{:?}", settled.notices);
        save_new(&root).unwrap_or_else(|e| panic!("the next save failed: {e}"));
        assert_eq!(snapshot(&root), expected(&new_files()));
        let _ = fs::remove_dir_all(&root);

        // (b) Staged file lost and the old file lost too: set aside, never block.
        let root = temp("f2b");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        fs::remove_file(dir.join("pass-1/views.bin")).unwrap();
        fs::remove_file(root.join("pass-1/views.bin")).unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "never blocks: {:?}", settled.refused);
        let entries = save_folder_entries(&root);
        assert_eq!(entries.len(), 1, "the folder is kept: {entries:?}");
        assert!(entries[0].starts_with(SET_ASIDE_PREFIX), "{entries:?}");
        assert!(
            settled
                .notices
                .iter()
                .any(|n| n.contains("two saves") && n.contains(&entries[0]) && n.contains("keep")),
            "{:?}",
            settled.notices
        );
        // The project opens (what is there) and saving works again.
        save_new(&root).unwrap_or_else(|e| panic!("the next save failed: {e}"));
        assert_eq!(snapshot(&root), expected(&new_files()));
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule 5 (F5): a file somebody wrote later is a third state — the folder is set aside with
    /// the "two saves" sentence, not opened as if it were fine.
    #[test]
    fn f5_a_file_changed_meanwhile_sets_the_folder_aside_with_the_two_saves_sentence() {
        let root = temp("f5");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        // Half swap of the first file.
        let rel = "pass-1/keyframes.bin";
        fs::create_dir_all(dir.join("old/pass-1")).unwrap();
        fs::rename(root.join(rel), dir.join("old").join(rel)).unwrap();
        fs::rename(dir.join(rel), root.join(rel)).unwrap();
        // Somebody wrote an unplaced file later: same length, within the time tolerance, other
        // content — the fingerprint must catch what the stamp cannot.
        fs::write(root.join("pass-1/views.bin"), b"FOR views").unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "never blocks: {:?}", settled.refused);
        let entries = save_folder_entries(&root);
        assert_eq!(entries.len(), 1, "{entries:?}");
        assert!(entries[0].starts_with(SET_ASIDE_PREFIX), "{entries:?}");
        assert!(
            settled.notices.iter().any(|n| n.contains("two saves") && n.contains(&entries[0])),
            "{:?}",
            settled.notices
        );
        // The settle touched nothing: the half-swapped state is as it was.
        assert_eq!(fs::read(root.join("pass-1/keyframes.bin")).unwrap(), b"new keyframes!!");
        assert_eq!(fs::read(root.join("pass-1/views.bin")).unwrap(), b"FOR views");
        // Saving works again.
        save_new(&root).unwrap_or_else(|e| panic!("the next save failed: {e}"));
        assert_eq!(snapshot(&root), expected(&new_files()));
        let _ = fs::remove_dir_all(&root);
    }

    /// F8: a project file missing after an interrupted swap is finished (the complete staged save
    /// repairs the project), never set aside and called deletable.
    #[test]
    fn f8_a_missing_project_file_is_finished_not_set_aside() {
        let root = temp("f8");
        write_files(&root, &old_files());
        crashed_save(&root);
        // The project file is gone from its place (a stick pulled during the last rename).
        fs::remove_file(root.join(PROJECT)).unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(snapshot(&root), expected(&new_files()), "the staged save was finished");
        assert!(
            settled.notices.iter().any(|n| n.contains("finished now")),
            "{:?}",
            settled.notices
        );
        assert!(
            !settled.notices.iter().any(|n| n.contains("can be deleted")),
            "not called deletable: {:?}",
            settled.notices
        );
        assert!(save_folder_entries(&root).is_empty(), "{:?}", save_folder_entries(&root));
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule 5, no record: a save folder without a record never began its swap — or finished and
    /// lost its record in the clean-up. Both are set aside with a sentence that says which, and
    /// never block.
    #[test]
    fn a_folder_without_a_record_is_set_aside_with_the_sentence_that_fits() {
        // No record, no old/ area: the swap never began.
        let root = temp("norecord");
        write_files(&root, &old_files());
        let dir = root.join(format!("{SAVE_FOLDER_PREFIX}1-2-3"));
        fs::create_dir_all(dir.join("pass-1")).unwrap();
        fs::write(dir.join(OWNER_FILE), serde_json::to_vec(&Owner::this_process()).unwrap()).unwrap();
        fs::write(dir.join("pass-1/keyframes.bin"), b"staged but never recorded").unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(snapshot(&root), expected(&old_files()), "the disk is untouched");
        let entries = save_folder_entries(&root);
        assert_eq!(entries.len(), 1, "{entries:?}");
        assert!(entries[0].starts_with(SET_ASIDE_PREFIX), "{entries:?}");
        assert!(
            settled.notices.iter().any(|n| n.contains("stopped before anything was replaced")),
            "{:?}",
            settled.notices
        );
        let _ = fs::remove_dir_all(&root);

        // No record but an old/ area: the swap finished and the clean-up lost the record.
        let root = temp("norecord-old");
        write_files(&root, &new_files());
        let dir = root.join(format!("{SAVE_FOLDER_PREFIX}1-2-4"));
        fs::create_dir_all(dir.join("old/pass-1")).unwrap();
        fs::write(dir.join(OWNER_FILE), serde_json::to_vec(&Owner::this_process()).unwrap()).unwrap();
        fs::write(dir.join("old/pass-1/keyframes.bin"), b"old keyframes").unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(snapshot(&root), expected(&new_files()), "the disk is untouched");
        assert!(
            settled.notices.iter().any(|n| n.contains("already finished")),
            "{:?}",
            settled.notices
        );
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule 6: a save settles an existing record first and never writes a second one beside it.
    #[test]
    fn a_save_settles_an_existing_record_first_and_never_writes_a_second_one() {
        let root = temp("rule6");
        write_files(&root, &old_files());
        crashed_save(&root);
        let ((), notices) = save_new(&root).expect("the save works");
        assert!(
            notices.iter().any(|n| n.contains("interrupted and has been finished")),
            "the earlier save was settled first: {notices:?}"
        );
        assert_eq!(snapshot(&root), expected(&new_files()));
        assert!(save_folder_entries(&root).is_empty(), "no folder left: {:?}", save_folder_entries(&root));
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule 6 (F4): when the existing record cannot be settled, the save refuses before writing
    /// its own — two records never coexist from one process.
    #[test]
    fn a_save_refuses_before_writing_a_second_record_when_the_first_cannot_be_settled() {
        let root = temp("rule6-refuse");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        let record_path = dir.join(COMMIT_FILE);
        // The record cannot be read just now (another program holds it open).
        block_reads(Some((&record_path, 100)));
        let result = save_new(&root);
        block_reads(None);
        assert!(result.is_err(), "the save refuses while the first record cannot be settled");
        assert_eq!(save_folder_entries(&root).len(), 1, "no second save folder: {:?}", save_folder_entries(&root));
        assert_eq!(snapshot(&root), expected(&old_files()), "nothing was touched");
        // Released: the next save settles the first and works.
        let ((), notices) = save_new(&root).expect("the next save works");
        assert!(notices.iter().any(|n| n.contains("finished")), "{notices:?}");
        assert_eq!(snapshot(&root), expected(&new_files()));
        assert!(save_folder_entries(&root).is_empty(), "{:?}", save_folder_entries(&root));
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule 6 (F4), two computers: of two records the one whose old project file matches is
    /// handled, the other is set aside by rule 5.
    #[test]
    fn of_two_records_the_one_whose_old_project_file_matches_is_handled_the_other_is_set_aside() {
        let root = temp("rule6-two");
        write_files(&root, &old_files());
        // Record A: built against the current old project file — it matches.
        crashed_save(&root);
        // Record B: built against a different old project file — it does not match.
        let scratch = temp("rule6-two-scratch");
        write_files(&scratch, &[(PROJECT, b"another old project"), ("pass-1/keyframes.bin", b"other old keys")]);
        let other_new: Vec<(&str, &[u8])> = vec![(PROJECT, b"other new project"), ("pass-1/keyframes.bin", b"other new keys")];
        let dir_b_scratch = interrupted_save_for_test(&scratch, PROJECT, &other_new, &[]);
        let dir_b = root.join(dir_b_scratch.file_name().unwrap());
        fs::rename(&dir_b_scratch, &dir_b).unwrap();
        let _ = fs::remove_dir_all(&scratch);

        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "never blocks: {:?}", settled.refused);
        assert_eq!(snapshot(&root), expected(&new_files()), "record A was finished");
        let entries = save_folder_entries(&root);
        assert_eq!(entries.len(), 1, "record B was set aside: {entries:?}");
        assert!(entries[0].starts_with(SET_ASIDE_PREFIX), "{entries:?}");
        assert!(settled.notices.iter().any(|n| n.contains("two saves")), "{:?}", settled.notices);
        // Saving works again.
        save_new(&root).unwrap_or_else(|e| panic!("the next save failed: {e}"));
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule 6, two computers with the same old state: both records match, so both are set aside —
    /// never blocked, never mixed.
    #[test]
    fn two_matching_records_are_both_set_aside_and_never_block() {
        let root = temp("rule6-both");
        write_files(&root, &old_files());
        crashed_save(&root);
        // A second record built against the same old state (another computer saved it too).
        let scratch = temp("rule6-both-scratch");
        write_files(&scratch, &old_files());
        let dir_b_scratch = crashed_save(&scratch);
        let dir_b = root.join(dir_b_scratch.file_name().unwrap());
        fs::rename(&dir_b_scratch, &dir_b).unwrap();
        let _ = fs::remove_dir_all(&scratch);

        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "never blocks: {:?}", settled.refused);
        assert_eq!(snapshot(&root), expected(&old_files()), "the disk is untouched");
        let entries = save_folder_entries(&root);
        assert_eq!(entries.len(), 2, "both set aside: {entries:?}");
        assert!(entries.iter().all(|n| n.starts_with(SET_ASIDE_PREFIX)), "{entries:?}");
        // Saving works again.
        save_new(&root).unwrap_or_else(|e| panic!("the next save failed: {e}"));
        assert_eq!(snapshot(&root), expected(&new_files()));
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule 7 (F1): a save says "saved" only when its own swap has finished; a failed save reports
    /// the failure and the unchanged disk, and the next save works.
    #[test]
    fn f1_a_failed_save_never_claims_success_and_the_next_save_works() {
        let root = temp("f1");
        write_files(&root, &old_files());
        save_new(&root).expect("the first save works");
        let before = snapshot(&root);
        // The second save fails on a held file.
        let held = root.join("pass-1/views.bin");
        block_replacing(Some(&held));
        let result = save_new(&root);
        block_replacing(None);
        let err = result.expect_err("the held file fails this save");
        assert!(err.contains("could not be put in place"), "{err}");
        assert!(err.contains("the project on disk is unchanged"), "{err}");
        assert!(!err.contains("saved in full"), "no success claim: {err}");
        assert_eq!(snapshot(&root), before, "byte for byte unchanged");
        assert!(save_folder_entries(&root).is_empty(), "nothing left over: {:?}", save_folder_entries(&root));
        // The next save works and only now says success.
        save_new(&root).unwrap_or_else(|e| panic!("the next save failed: {e}"));
        assert_eq!(snapshot(&root), expected(&new_files()));
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule 2/3: a removal is moved into the save folder (never deleted outright) and restored
    /// when the save goes back.
    #[test]
    fn a_removal_is_moved_aside_and_restored_when_the_save_goes_back() {
        // A save that removes a file: after the swap the file is gone.
        let root = temp("removal");
        let mut old = old_files();
        old.push(("pass-1/old.json", b"old extra"));
        write_files(&root, &old);
        let result = save_set(&root, || Ok(PROJECT.to_string()), || {
            for (rel, bytes) in new_files() {
                atomic_write(&root.join(rel), bytes).map_err(|e| e.to_string())?;
            }
            remove_after(&root.join("pass-1/old.json"));
            Ok(())
        });
        assert!(result.is_ok(), "{:?}", result.err());
        assert!(!root.join("pass-1/old.json").exists(), "removed after the swap");
        assert_eq!(snapshot(&root), expected(&new_files()));
        let _ = fs::remove_dir_all(&root);

        // A crashed save whose swap had moved the removal aside, with a staged file lost so the
        // open puts it back: the removed file is restored.
        let root = temp("removal-goback");
        write_files(&root, &old);
        let dir = interrupted_save_for_test(&root, PROJECT, &new_files(), &["pass-1/old.json"]);
        fs::create_dir_all(dir.join("old/pass-1")).unwrap();
        fs::rename(root.join("pass-1/old.json"), dir.join("old/pass-1/old.json")).unwrap();
        fs::remove_file(dir.join("pass-1/views.bin")).unwrap(); // finishing impossible
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(snapshot(&root), expected(&old), "put back, the removed file restored");
        assert!(settled.notices.iter().any(|n| n.contains("put back")), "{:?}", settled.notices);
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule a: a removal whose place changed meanwhile, or whose content was never fingerprinted,
    /// is never done.
    #[test]
    fn a_removal_that_is_not_certain_is_never_done() {
        // The place changed meanwhile: a third state — the folder is set aside, the file stays.
        let root = temp("removal-changed");
        let mut old = old_files();
        old.push(("pass-1/old.json", b"old extra"));
        write_files(&root, &old);
        interrupted_save_for_test(&root, PROJECT, &new_files(), &["pass-1/old.json"]);
        fs::write(root.join("pass-1/old.json"), b"someone else's content").unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(fs::read(root.join("pass-1/old.json")).unwrap(), b"someone else's content", "never removed");
        let _ = fs::remove_dir_all(&root);

        // The content could not be read when the record was written (empty fingerprint): the
        // removal is skipped even when the stamp matches.
        let root = temp("removal-unverifiable");
        write_files(&root, &old);
        let dir = interrupted_save_for_test(&root, PROJECT, &new_files(), &["pass-1/old.json"]);
        let record_path = dir.join(COMMIT_FILE);
        let mut record: CommitRecord = serde_json::from_slice(&fs::read(&record_path).unwrap()).unwrap();
        record.removals[0].sha.clear();
        fs::write(&record_path, serde_json::to_vec(&record).unwrap()).unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(fs::read(root.join("pass-1/old.json")).unwrap(), b"old extra", "an unverifiable removal is never done");
        let _ = fs::remove_dir_all(&root);
    }

    /// Rule a, files: a same-length rewrite inside the time tolerance is caught by the
    /// fingerprint, not trusted on the stamp alone.
    #[test]
    fn a_same_length_rewrite_within_the_tolerance_is_caught_by_the_fingerprint() {
        let root = temp("fingerprint");
        write_files(&root, &old_files());
        crashed_save(&root);
        // Same length as "old keyframes" (12 bytes), written within the 2 s tolerance.
        fs::write(root.join("pass-1/keyframes.bin"), b"for keyframes").unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "never blocks: {:?}", settled.refused);
        // A third state: neither finished nor put back — set aside, the file untouched.
        assert_eq!(fs::read(root.join("pass-1/keyframes.bin")).unwrap(), b"for keyframes");
        let entries = save_folder_entries(&root);
        assert_eq!(entries.len(), 1, "{entries:?}");
        assert!(entries[0].starts_with(SET_ASIDE_PREFIX), "{entries:?}");
        let _ = fs::remove_dir_all(&root);
    }

    /// The place-stamp tolerances (FAT rounds times, time zones shift them by whole hours).
    #[test]
    fn place_stamps_compare_with_the_fat_and_timezone_tolerances() {
        let a = PlaceStamp { len: 10, mtime_ns: 1_000_000_000_000 };
        let at = |len: u64, delta_ns: u64| Some(PlaceStamp { len, mtime_ns: 1_000_000_000_000 + delta_ns });
        assert!(places_equal(Some(a), at(10, 0)));
        assert!(places_equal(Some(a), at(10, 2_000_000_000)), "2 s tolerance");
        assert!(!places_equal(Some(a), at(10, 2_000_000_001)), "over the tolerance");
        assert!(places_equal(Some(a), at(10, 3 * 3_600_000_000_000)), "whole hours");
        assert!(!places_equal(Some(a), at(10, 3 * 3_600_000_000_000 + 1)), "hours plus a second");
        assert!(!places_equal(Some(a), at(10, 25 * 3_600_000_000_000)), "over 24 hours");
        assert!(!places_equal(Some(a), at(11, 0)), "another length");
        assert!(places_equal(None, None));
        assert!(!places_equal(Some(a), None));
        assert!(!places_equal(None, Some(a)));
    }

    /// F10: the mechanisms that carried a removal into a newer save are gone — the record has no
    /// `supersedes` and no carried removals, and a newer save rewrites every file it keeps.
    #[test]
    fn f10_no_carried_removals_and_a_newer_save_rewrites_what_it_keeps() {
        let root = temp("f10");
        let mut old = old_files();
        old.push(("pass-1/old.json", b"old extra"));
        write_files(&root, &old);
        // A crashed save that would remove pass-1/old.json.
        let dir = interrupted_save_for_test(&root, PROJECT, &new_files(), &["pass-1/old.json"]);
        let json: serde_json::Value = serde_json::from_slice(&fs::read(dir.join(COMMIT_FILE)).unwrap()).unwrap();
        let obj = json.as_object().unwrap();
        assert!(!obj.contains_key("supersedes"), "no supersedes in the record: {json}");
        assert_eq!(obj.get("format").and_then(|f| f.as_u64()), Some(2), "record format 2: {json}");
        // The newer save settles the first (finishing it removes old.json) and then writes every
        // file it keeps — among them old.json, which it still holds.
        let mut newer = new_files();
        newer.push(("pass-1/old.json", b"old extra"));
        let result = save_set(&root, || Ok(PROJECT.to_string()), || {
            for &(rel, bytes) in &newer {
                atomic_write(&root.join(rel), bytes).map_err(|e| e.to_string())?;
            }
            Ok(())
        });
        assert!(result.is_ok(), "{:?}", result.err());
        assert_eq!(fs::read(root.join("pass-1/old.json")).unwrap(), b"old extra", "the newer save's file is in place");
        assert_eq!(snapshot(&root), expected(&newer));
        let _ = fs::remove_dir_all(&root);
    }

    /// F14: a record that names a path outside the project's own areas is never acted on.
    #[test]
    fn a_record_naming_a_path_outside_the_project_is_never_acted_on() {
        for bad in ["../outside.bin", "/etc/passwd", "pass-1/../../evil.bin"] {
            let root = temp(&format!("paths-{}", bad.replace(['/', '.'], "_")));
            write_files(&root, &old_files());
            let dir = crashed_save(&root);
            let record_path = dir.join(COMMIT_FILE);
            let mut record: CommitRecord = serde_json::from_slice(&fs::read(&record_path).unwrap()).unwrap();
            record.files[0].path = bad.to_string();
            fs::write(&record_path, serde_json::to_vec(&record).unwrap()).unwrap();
            let settled = settle_save_folders(&root);
            assert!(settled.refused.is_none(), "{bad}: never blocks: {:?}", settled.refused);
            assert_eq!(snapshot(&root), expected(&old_files()), "{bad}: the disk is untouched");
            let entries = save_folder_entries(&root);
            assert_eq!(entries.len(), 1, "{bad}: {entries:?}");
            assert!(entries[0].starts_with(SET_ASIDE_PREFIX), "{bad}: {entries:?}");
            let _ = fs::remove_dir_all(&root);
        }
    }

    /// F14: a file the save wrote and also registered for removal is not removed (the record
    /// keeps only real removals), and the project file is last in the record.
    #[test]
    fn a_written_file_is_not_removed_and_the_project_file_is_last() {
        let root = temp("written-not-removed");
        write_files(&root, &old_files());
        let result = save_set(&root, || Ok(PROJECT.to_string()), || {
            for (rel, bytes) in new_files() {
                atomic_write(&root.join(rel), bytes).map_err(|e| e.to_string())?;
            }
            // Registered for removal after being written: a caller's mistake the record must absorb.
            remove_after(&root.join("pass-1/views.bin"));
            Ok(())
        });
        assert!(result.is_ok(), "{:?}", result.err());
        assert_eq!(fs::read(root.join("pass-1/views.bin")).unwrap(), b"new views!!", "the written file stays");
        assert_eq!(snapshot(&root), expected(&new_files()));
        let _ = fs::remove_dir_all(&root);
    }

    /// F14: a failed record write leaves no folder and replaces nothing.
    #[test]
    fn a_failed_record_write_leaves_no_folder_and_replaces_nothing() {
        let total = clean_save_ops();
        let mut hit = 0;
        for at in 0..total {
            let root = temp(&format!("record-{at}"));
            write_files(&root, &old_files());
            let before = snapshot(&root);
            arm_op_hook(Some(at), false);
            let result = save_new(&root);
            arm_op_hook(None, false);
            if let Err(e) = result {
                if e.contains("the save's record could not be written") {
                    hit += 1;
                    assert_eq!(snapshot(&root), before, "operation {at}: nothing was replaced");
                    assert!(save_folder_entries(&root).is_empty(), "operation {at}: no folder left");
                }
            }
            let _ = fs::remove_dir_all(&root);
        }
        assert!(hit > 0, "no operation hit the record write");
    }

    /// A large file whose first and last 64 KiB are the same for every mark: only the middle
    /// differs, so a fingerprint of the edges cannot tell two marks apart (finding 1).
    fn patterned(len: usize) -> Vec<u8> {
        (0..len).map(|i| (i % 251) as u8).collect()
    }

    fn with_middle_mark(base: &[u8], mark: &[u8]) -> Vec<u8> {
        let mut v = base.to_vec();
        let at = v.len() / 2;
        v[at..at + mark.len()].copy_from_slice(mark);
        v
    }

    /// Finding 1 (high), held file without a crash: old and new keyframes have the same length
    /// and differ only in the middle. The swap stops at the held project file; the put-back must
    /// restore the old keyframes too — old and new are not "the same content" because their edges
    /// match. On the old code the false same-content verdict left the new keyframes in place and
    /// deleted the old copy with the save folder.
    #[test]
    fn a_same_length_change_in_the_middle_is_put_back_when_the_swap_fails() {
        let root = temp("mid-change-putback");
        let base = patterned(200 * 1024);
        let old_kf = with_middle_mark(&base, b"OLD-MIDDLE");
        let new_kf = with_middle_mark(&base, b"NEW-MIDDLE");
        write_files(
            &root,
            &[(PROJECT, b"old project file"), ("pass-1/keyframes.bin", &old_kf), ("pass-1/views.bin", b"old views")],
        );
        let before = snapshot(&root);
        block_replacing(Some(&root.join(PROJECT)));
        let result = save_set(&root, || Ok(PROJECT.to_string()), || {
            atomic_write(&root.join("pass-1/keyframes.bin"), &new_kf).map_err(|e| e.to_string())?;
            atomic_write(&root.join("pass-1/views.bin"), b"new views!!").map_err(|e| e.to_string())?;
            atomic_write(&root.join(PROJECT), b"new project file v2").map_err(|e| e.to_string())?;
            Ok(())
        });
        block_replacing(None);
        assert!(result.is_err(), "the held project file stops the save: {result:?}");
        assert_eq!(snapshot(&root), before, "the whole old state is back, the keyframes included");
        assert!(save_folder_entries(&root).is_empty(), "left over: {:?}", save_folder_entries(&root));
        let _ = fs::remove_dir_all(&root);
    }

    /// Finding 1 (high), crash before the swap: the same same-length middle change. The open must
    /// finish the save — the staged new keyframes go in place — not mistake the old place for the
    /// new file because the length and the edge fingerprint match, skip it and delete the staged
    /// change with the folder.
    #[test]
    fn a_crash_before_the_swap_with_a_same_length_change_is_finished_and_the_change_kept() {
        let root = temp("mid-change-crash");
        let base = patterned(200 * 1024);
        let old_kf = with_middle_mark(&base, b"OLD-MIDDLE");
        let new_kf = with_middle_mark(&base, b"NEW-MIDDLE");
        write_files(
            &root,
            &[(PROJECT, b"old project file"), ("pass-1/keyframes.bin", &old_kf), ("pass-1/views.bin", b"old views")],
        );
        interrupted_save_for_test(
            &root,
            PROJECT,
            &[("pass-1/keyframes.bin", &new_kf), ("pass-1/views.bin", b"new views!!"), (PROJECT, b"new project file v2")],
            &[],
        );
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(fs::read(root.join("pass-1/keyframes.bin")).unwrap(), new_kf, "the staged change is put in place");
        assert_eq!(fs::read(root.join(PROJECT)).unwrap(), b"new project file v2");
        assert_eq!(fs::read(root.join("pass-1/views.bin")).unwrap(), b"new views!!");
        let _ = fs::remove_dir_all(&root);
    }

    /// Finding 2 (high), record time: an old file that cannot be read when the record is written
    /// (held open by another program) fails the save BEFORE the record — an empty old fingerprint
    /// would make the place unverifiable later and the put-back impossible. On the old code the
    /// unreadable fingerprint was swallowed and the save went on.
    #[cfg(unix)]
    #[test]
    fn an_old_file_that_cannot_be_read_when_the_record_is_written_fails_the_save_before_anything_is_replaced() {
        use std::os::unix::fs::PermissionsExt;
        let root = temp("unreadable-old");
        write_files(&root, &old_files());
        let before = snapshot(&root);
        let views = root.join("pass-1/views.bin");
        fs::set_permissions(&views, fs::Permissions::from_mode(0o000)).unwrap();
        let result = save_new(&root);
        fs::set_permissions(&views, fs::Permissions::from_mode(0o644)).unwrap();
        assert!(result.is_err(), "the save refuses before its record: {result:?}");
        assert_eq!(snapshot(&root), before, "nothing was replaced");
        assert!(save_folder_entries(&root).is_empty(), "left over: {:?}", save_folder_entries(&root));
        // The next save works once the file can be read.
        save_new(&root).unwrap_or_else(|e| panic!("the next save failed: {e}"));
        assert_eq!(snapshot(&root), expected(&new_files()));
        let _ = fs::remove_dir_all(&root);
    }

    /// Finding 2 / rule 7, removals: a removal target that cannot be read when the record is
    /// written refuses the save BEFORE the record. An empty hash would let the swap skip the
    /// removal silently while the save claims success — seen in the app's fail matrix: the save
    /// said "saved", the removed file stayed, and no record was left to finish it.
    #[cfg(unix)]
    #[test]
    fn a_removal_target_that_cannot_be_read_when_the_record_is_written_fails_the_save_before_anything_is_replaced() {
        use std::os::unix::fs::PermissionsExt;
        let root = temp("unreadable-removal");
        let mut old = old_files();
        old.push(("pass-1/old.json", b"old extra"));
        write_files(&root, &old);
        let before = snapshot(&root);
        let target = root.join("pass-1/old.json");
        let save = |root: &Path| {
            save_set(root, || Ok(PROJECT.to_string()), || {
                for (rel, bytes) in new_files() {
                    atomic_write(&root.join(rel), bytes).map_err(|e| e.to_string())?;
                }
                remove_after(&root.join("pass-1/old.json"));
                Ok(())
            })
        };
        fs::set_permissions(&target, fs::Permissions::from_mode(0o000)).unwrap();
        let result = save(&root);
        fs::set_permissions(&target, fs::Permissions::from_mode(0o644)).unwrap();
        assert!(result.is_err(), "the save refuses before its record: {result:?}");
        assert_eq!(snapshot(&root), before, "nothing was replaced");
        assert!(save_folder_entries(&root).is_empty(), "left over: {:?}", save_folder_entries(&root));
        // The next save works once the file can be read, and the removal happens.
        let result = save(&root);
        assert!(result.is_ok(), "the next save failed: {:?}", result.err());
        assert!(!target.exists(), "removed after the swap");
        assert_eq!(snapshot(&root), expected(&new_files()));
        let _ = fs::remove_dir_all(&root);
    }

    /// Finding 2 (high), put-back: one file that cannot be verified or moved must not abort the
    /// whole go-back — every other file is still restored, and the one problem is reported. On
    /// the old code the first problem returned early and the files after it stayed new (a mix).
    #[test]
    fn a_go_back_restores_every_file_it_can_and_reports_the_one_it_cannot() {
        let root = temp("goback-continues");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        let record = match read_commit(&dir) {
            RecordState::Valid(r) => r,
            _ => panic!("no valid record"),
        };
        // Simulate the swap of keyframes and views (the project file not yet): old aside, new in place.
        for rel in ["pass-1/keyframes.bin", "pass-1/views.bin"] {
            let oldcopy = dir.join(OLD_AREA).join(rel);
            fs::create_dir_all(oldcopy.parent().unwrap()).unwrap();
            fs::rename(root.join(rel), &oldcopy).unwrap();
            fs::rename(dir.join(rel), root.join(rel)).unwrap();
        }
        // views cannot be moved back (held); keyframes, later in the reverse loop, can.
        block_replacing(Some(&root.join("pass-1/views.bin")));
        let result = goback_files(&root, &dir, &record);
        block_replacing(None);
        assert!(result.is_err(), "the held file is reported: {}", result.err().map(|e| e.to_string()).unwrap_or_default());
        assert_eq!(fs::read(root.join("pass-1/keyframes.bin")).unwrap(), b"old keyframes", "the file after the held one is still restored");
        assert_eq!(fs::read(root.join("pass-1/views.bin")).unwrap(), b"new views!!", "the held file is left and reported");
        assert_eq!(fs::read(root.join(PROJECT)).unwrap(), b"old project file", "the never-swapped project file is left alone");
        let _ = fs::remove_dir_all(&root);
    }

    /// Finding 5 (low): a set-aside that fails is not silent — the one plain sentence is still
    /// said (the project may hold files of two saves, the folder is kept), and the open never
    /// blocks. On the old code the failure was only a log line.
    #[test]
    fn a_set_aside_that_fails_still_says_the_sentence_and_never_blocks_the_open() {
        let root = temp("setaside-fails");
        write_files(&root, &old_files());
        crashed_save(&root);
        // A third project version: neither finishing nor putting back is possible (rule 5).
        fs::write(root.join(PROJECT), b"another project file entirely").unwrap();
        // The folder cannot be moved aside: the project folder is read-only.
        let mut perms = fs::metadata(&root).unwrap().permissions();
        perms.set_readonly(true);
        fs::set_permissions(&root, perms).unwrap();
        let settled = settle_save_folders(&root);
        let mut perms = fs::metadata(&root).unwrap().permissions();
        perms.set_readonly(false);
        fs::set_permissions(&root, perms).unwrap();
        assert!(settled.refused.is_none(), "the open never blocks: {:?}", settled.refused);
        assert!(
            settled.notices.iter().any(|n| n.contains("two saves")),
            "the sentence is said even when the folder could not be moved: {:?}",
            settled.notices
        );
        assert_eq!(save_folder_entries(&root).len(), 1, "the folder is kept: {:?}", save_folder_entries(&root));
        let _ = fs::remove_dir_all(&root);
    }

    /// Finding 5 (low) with rule 6: when the existing record cannot be set aside, a save refuses
    /// instead of writing a second record beside it. On the old code the silent failure let the
    /// save proceed and write its own record next to the first.
    #[cfg(unix)]
    #[test]
    fn a_save_refuses_when_an_existing_record_cannot_be_set_aside_instead_of_writing_a_second_one() {
        let root = temp("setaside-save-refuses");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        fs::write(root.join(PROJECT), b"another project file entirely").unwrap();
        let mut perms = fs::metadata(&root).unwrap().permissions();
        perms.set_readonly(true);
        fs::set_permissions(&root, perms).unwrap();
        let result = save_new(&root);
        let mut perms = fs::metadata(&root).unwrap().permissions();
        perms.set_readonly(false);
        fs::set_permissions(&root, perms).unwrap();
        let err = result.expect_err("the save refuses rather than writing a second record");
        let name = dir.file_name().unwrap().to_string_lossy().into_owned();
        assert!(err.contains(&name), "the refusal names the folder that could not be set aside: {err}");
        assert_eq!(save_folder_entries(&root), vec![name], "no second record folder");
        let _ = fs::remove_dir_all(&root);
    }

    /// Not counted in the review: after a save was reported, a clean-up that failed (the record
    /// and folder are still there) must never lead a later open to UNDO that save. Once the
    /// project file — swapped last — verifiably holds the new content, the save is committed: the
    /// open finishes or sets aside, never puts back. On the old code a lost new file flipped the
    /// decision to put-back and restored the whole old state over the reported save.
    #[test]
    fn a_finished_swap_whose_clean_up_failed_is_never_put_back_by_a_later_open() {
        let root = temp("committed-never-goback");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        let record = match read_commit(&dir) {
            RecordState::Valid(r) => r,
            _ => panic!("no valid record"),
        };
        // Simulate the whole swap, as if it had finished and the clean-up then failed (record kept).
        for f in &record.files {
            let dest = root.join(&f.path);
            if f.place.is_some() {
                let oldcopy = dir.join(OLD_AREA).join(&f.path);
                fs::create_dir_all(oldcopy.parent().unwrap()).unwrap();
                fs::rename(&dest, &oldcopy).unwrap();
            }
            fs::rename(dir.join(&f.path), &dest).unwrap();
        }
        // One new file is lost meanwhile (user cleanup, antivirus).
        fs::remove_file(root.join("pass-1/keyframes.bin")).unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(fs::read(root.join(PROJECT)).unwrap(), b"new project file v2", "the reported save is not undone");
        assert!(!root.join("pass-1/keyframes.bin").exists(), "the old keyframes are not restored over the loss");
        assert!(settled.notices.iter().any(|n| n.contains("two saves")), "{:?}", settled.notices);
        let _ = fs::remove_dir_all(&root);
    }

    /// Finding 7a: the swap re-checks every place against the record before it overwrites it —
    /// stamp AND whole-content hash. A same-length rewrite within the time tolerance (somebody
    /// wrote the file meanwhile) must stop the swap, not be moved aside and replaced. Switching
    /// the hash check off (the stamp alone) lets the swap run over the changed file.
    #[test]
    fn f7a_the_swap_overwrites_no_place_that_changed_meanwhile() {
        let root = temp("f7a-changed-place");
        write_files(&root, &old_files());
        let dir = interrupted_save_for_test(&root, PROJECT, &new_files(), &[]);
        let record = match read_commit(&dir) {
            RecordState::Valid(r) => r,
            _ => panic!("no valid record"),
        };
        // Somebody rewrites the first file: same length, within the 2 s stamp tolerance.
        fs::write(root.join("pass-1/keyframes.bin"), b"OLD KEYFRAMES").unwrap();
        let result = swap_forward(&root, &dir, &record);
        assert!(matches!(result, Err(Stop::Changed { .. })), "a changed place stops the swap");
        assert_eq!(fs::read(root.join("pass-1/keyframes.bin")).unwrap(), b"OLD KEYFRAMES", "the changed file is untouched");
        assert!(dir.join("pass-1/keyframes.bin").exists(), "the staged file stays");
        let _ = fs::remove_dir_all(&root);
    }

    /// Finding 7b: every staged file is re-verified (length and whole-content hash) before it is
    /// placed. A staged file corrupted in the middle at the same length must stop the swap.
    /// Switching the check off places the corrupted bytes.
    #[test]
    fn f7b_the_swap_places_no_staged_file_that_is_not_whole() {
        let root = temp("f7b-staged-corrupt");
        write_files(&root, &old_files());
        let base = patterned(200 * 1024);
        let new_kf = with_middle_mark(&base, b"NEW-MIDDLE");
        let dir = interrupted_save_for_test(
            &root,
            PROJECT,
            &[("pass-1/keyframes.bin", &new_kf), ("pass-1/views.bin", b"new views!!"), (PROJECT, b"new project file v2")],
            &[],
        );
        let record = match read_commit(&dir) {
            RecordState::Valid(r) => r,
            _ => panic!("no valid record"),
        };
        // The staged file is corrupted in the middle, at the same length (a pulled stick, an
        // antivirus, a user cleanup).
        let staged = dir.join("pass-1/keyframes.bin");
        let corrupted = with_middle_mark(&new_kf, b"CORRUPTED");
        fs::write(&staged, &corrupted).unwrap();
        let before = snapshot(&root);
        let result = swap_forward(&root, &dir, &record);
        assert!(matches!(result, Err(Stop::StagedLost { .. })), "a damaged staged file stops the swap");
        assert_eq!(snapshot(&root), before, "nothing was placed");
        let _ = fs::remove_dir_all(&root);
    }

    /// Finding 7c: a place counts as the new content only when the staged file is gone AND the
    /// whole-content hash matches — the length alone never does. Here a crash swapped the
    /// keyframes, and somebody then rewrote the place at the same length: the open must set the
    /// folder aside (two saves), not finish the save over the foreign bytes. Switching the hash
    /// check off finishes the save and mixes the third content in.
    #[test]
    fn f7c_a_same_length_rewrite_of_a_swapped_file_is_not_the_new_content() {
        let root = temp("f7c-third-content");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        // Simulate the crash mid-swap: the keyframes are in place, their old copy aside.
        let oldcopy = dir.join(OLD_AREA).join("pass-1/keyframes.bin");
        fs::create_dir_all(oldcopy.parent().unwrap()).unwrap();
        fs::rename(root.join("pass-1/keyframes.bin"), &oldcopy).unwrap();
        fs::rename(dir.join("pass-1/keyframes.bin"), root.join("pass-1/keyframes.bin")).unwrap();
        // Somebody rewrites the place meanwhile: the same length as the new file, other bytes.
        fs::write(root.join("pass-1/keyframes.bin"), b"THIRD KEYFRAMES").unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert_eq!(fs::read(root.join(PROJECT)).unwrap(), b"old project file", "the project file stays old");
        assert_eq!(fs::read(root.join("pass-1/views.bin")).unwrap(), b"old views", "nothing else was finished");
        assert_eq!(fs::read(root.join("pass-1/keyframes.bin")).unwrap(), b"THIRD KEYFRAMES", "the foreign bytes are left alone");
        let entries = save_folder_entries(&root);
        assert_eq!(entries.len(), 1, "{:?}", entries);
        assert!(entries[0].starts_with(SET_ASIDE_PREFIX), "the folder is set aside: {:?}", entries);
        assert!(settled.notices.iter().any(|n| n.contains("two saves")), "{:?}", settled.notices);
        let _ = fs::remove_dir_all(&root);
    }

    /// Finding 7d: a file the save can do without (optional) does not stop the swap when its
    /// place is held — the old file stays, the staged file is KEPT (while it exists the place
    /// cannot be taken for the new content, finding 1), and the save goes on without the file.
    /// Switching the branch off fails the whole swap; deleting the staged file loses the new
    /// content.
    #[test]
    fn f7d_an_optional_file_that_cannot_be_placed_keeps_its_staged_file() {
        let root = temp("f7d-optional");
        write_files(&root, &old_files());
        let dir = interrupted_save_for_test(&root, PROJECT, &new_files(), &[]);
        // The first file becomes one the save can do without.
        let record_path = dir.join(COMMIT_FILE);
        let mut record: CommitRecord = serde_json::from_slice(&fs::read(&record_path).unwrap()).unwrap();
        record.files[0].optional = true;
        fs::write(&record_path, serde_json::to_vec(&record).unwrap()).unwrap();
        let record = match read_commit(&dir) {
            RecordState::Valid(r) => r,
            _ => panic!("no valid record"),
        };
        block_replacing(Some(&root.join("pass-1/keyframes.bin")));
        let result = swap_forward(&root, &dir, &record);
        block_replacing(None);
        assert!(result.is_ok(), "the save goes on without the optional file");
        assert_eq!(fs::read(root.join("pass-1/keyframes.bin")).unwrap(), b"old keyframes", "the old file stays");
        assert!(dir.join("pass-1/keyframes.bin").exists(), "the staged file is kept");
        assert_eq!(fs::read(root.join("pass-1/views.bin")).unwrap(), b"new views!!", "the other files are placed");
        assert_eq!(fs::read(root.join(PROJECT)).unwrap(), b"new project file v2", "the project file is placed");
        let _ = fs::remove_dir_all(&root);
    }

    /// Finding 7e: a record that names a path outside the project folder is never acted on.
    /// Without the path check the record validates and the finish writes the staged file to
    /// `../<name>.bin` — outside the project. (The older test with a `../` path passed without
    /// the check because that record was unfinishable anyway; this one is finishable.)
    #[test]
    fn f7e_a_record_path_outside_the_project_is_never_written() {
        let root = temp("f7e-escape");
        write_files(&root, &old_files());
        let escape = root.join("..").join(format!("{}.bin", root.file_name().unwrap().to_string_lossy()));
        let rel = format!("../{}.bin", root.file_name().unwrap().to_string_lossy());
        let _ = interrupted_save_for_test(&root, PROJECT, &[(rel.as_str(), b"escaped content"), (PROJECT, b"new project file v2")], &[]);
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert!(!escape.exists(), "nothing is written outside the project: {}", escape.display());
        assert_eq!(fs::read(root.join(PROJECT)).unwrap(), b"old project file", "the project file stays old");
        let entries = save_folder_entries(&root);
        assert_eq!(entries.len(), 1, "{:?}", entries);
        assert!(entries[0].starts_with(SET_ASIDE_PREFIX), "the folder is set aside: {:?}", entries);
        let _ = fs::remove_file(&escape);
        let _ = fs::remove_dir_all(&root);
    }

    /// Finding 7f: a record of a newer format refuses the open or save in one plain sentence and
    /// stays where it is — a newer ScanCraft has to open the project. Switching the refusal off
    /// sorts the folder away as an ordinary damaged record.
    #[test]
    fn f7f_a_newer_record_format_refuses_and_stays() {
        let root = temp("f7f-newer-format");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        let record_path = dir.join(COMMIT_FILE);
        let mut record: CommitRecord = serde_json::from_slice(&fs::read(&record_path).unwrap()).unwrap();
        record.format = 999;
        fs::write(&record_path, serde_json::to_vec(&record).unwrap()).unwrap();
        let before = snapshot(&root);
        let settled = settle_save_folders(&root);
        assert!(settled.refused.as_deref().is_some_and(|s| s.contains("newer format")), "{:?}", settled.refused);
        assert_eq!(snapshot(&root), before, "nothing was touched");
        let entries = save_folder_entries(&root);
        assert_eq!(entries.len(), 1, "{:?}", entries);
        assert!(entries[0].starts_with(SAVE_FOLDER_PREFIX), "the folder stays: {:?}", entries);
        let _ = fs::remove_dir_all(&root);
    }

    /// Finding 7g: the read-only look refuses a damaged record in one plain sentence (a normal
    /// open sorts it out). Switching the refusal off opens the project over a folder whose
    /// record cannot be read.
    #[test]
    fn f7g_the_read_only_look_refuses_a_damaged_record() {
        let root = temp("f7g-damaged-readonly");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        fs::write(dir.join(COMMIT_FILE), b"this is no record").unwrap();
        match inspect_save_folders_read_only(&root) {
            ReadOnlySave::Refuse(s) => assert!(s.contains("damaged"), "{s}"),
            _ => panic!("a damaged record refuses the read-only open"),
        }
        let _ = fs::remove_dir_all(&root);
    }

    // ------------------------------------------------------- Review findings B and D (run 5)
    // Finding B: the put-back reported failure for files it never swapped (their staged copy is
    // still there), which kept the record and let a later open publish — or warn about — a save
    // that was reported failed. Finding D: a save that fails after settling an earlier interrupted
    // save lost the settle's sentences.

    /// Finding B, held place: a file whose staged copy is still there and whole was never
    /// swapped — the put-back leaves its place alone and says nothing, even when the place
    /// cannot be read (another program holds it open). On the unfixed code the unreadable place
    /// failed the whole put-back and kept the record. Unix only: the hold is a file without read
    /// permission, whose metadata (and modification time) stays readable.
    #[cfg(unix)]
    #[test]
    fn b_goback_leaves_a_never_swapped_file_alone_even_when_its_place_cannot_be_read() {
        use std::os::unix::fs::PermissionsExt;
        let root = temp("b-goback-held-place");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        let record = match read_commit(&dir) {
            RecordState::Valid(r) => r,
            _ => panic!("no valid record"),
        };
        let place = root.join("pass-1/keyframes.bin");
        let mut perms = fs::metadata(&place).unwrap().permissions();
        perms.set_mode(0o000);
        fs::set_permissions(&place, perms).unwrap();
        let result = goback_files(&root, &dir, &record);
        let mut perms = fs::metadata(&place).unwrap().permissions();
        perms.set_mode(0o644);
        fs::set_permissions(&place, perms).unwrap();
        if let Err(e) = &result {
            panic!("a never-swapped file's unreadable place says nothing: {e}");
        }
        assert_eq!(fs::read(&place).unwrap(), b"old keyframes", "the place is untouched");
        let _ = fs::remove_dir_all(&root);
    }

    /// Finding B, foreign write: somebody wrote the place of a file this save never swapped (its
    /// staged copy is still there). The put-back leaves the foreign bytes alone and says nothing
    /// — on the unfixed code it reported the put-back as failed and kept the record, so the next
    /// open warned about two saves over a save that was reported failed.
    #[test]
    fn b_goback_leaves_a_foreign_written_place_of_a_never_swapped_file_alone() {
        let root = temp("b-goback-foreign-place");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        let record = match read_commit(&dir) {
            RecordState::Valid(r) => r,
            _ => panic!("no valid record"),
        };
        // Somebody rewrites the place: same length, within the 2 s stamp tolerance, other bytes.
        fs::write(root.join("pass-1/keyframes.bin"), b"foreign keys!").unwrap();
        let result = goback_files(&root, &dir, &record);
        if let Err(e) = &result {
            panic!("a never-swapped file's foreign place says nothing: {e}");
        }
        assert_eq!(fs::read(root.join("pass-1/keyframes.bin")).unwrap(), b"foreign keys!", "the foreign bytes are untouched");
        assert!(dir.join("pass-1/keyframes.bin").exists(), "the staged file stays");
        let _ = fs::remove_dir_all(&root);
    }

    /// Finding D: when a save fails after settling an earlier interrupted save, the error carries
    /// the settle's sentences too — the user must not lose what the settle did (here: a folder
    /// was set aside as possibly holding files of two saves). On the unfixed code only the
    /// save's own error was returned.
    #[test]
    fn d_a_failed_save_carries_the_settle_notices() {
        let root = temp("d-failed-save-carries-notices");
        write_files(&root, &old_files());
        // An interrupted save that can neither be finished nor put back: a staged file is lost
        // and its place was written by somebody else.
        let dir = crashed_save(&root);
        fs::remove_file(dir.join("pass-1/views.bin")).unwrap();
        fs::write(root.join("pass-1/views.bin"), b"foreign views!").unwrap();
        // The save settles that record (set aside, rule 5) and then fails on a full drive.
        crate::fsutil::fail_writes_after(Some(0));
        let result = save_new(&root);
        crate::fsutil::fail_writes_after(None);
        let err = result.expect_err("the save fails on the full drive");
        assert!(err.contains("may hold files of two saves"), "the settle's sentence is in the error: {err}");
        assert!(err.contains("No space left"), "the save's own error is there too: {err}");
        // The set-aside folder is kept, and the next save works.
        assert!(
            save_folder_entries(&root).iter().any(|n| n.starts_with("unfinished-save-")),
            "the set-aside folder is kept: {:?}",
            save_folder_entries(&root)
        );
        save_new(&root).expect("the next save works");
        let _ = fs::remove_dir_all(&root);
    }

    /// save-core-2: a save stages a second copy of nearly the whole project, so on a full drive
    /// the user got only the system's error text. The error now says that the drive is full, why
    /// the save needs the room, how much is free, that the project on disk is unchanged, and what
    /// to do — and it names the leftover folders that can be deleted, with their sizes. The
    /// original error stays in the text.
    #[test]
    fn a_save_on_a_full_drive_says_what_happened_and_leaves_the_project_unchanged() {
        let root = temp("full-drive-says");
        write_files(&root, &old_files());
        // The leftover of an earlier interrupted save, kept beside the project: its room is free
        // for the taking.
        let aside = root.join(format!("{SET_ASIDE_PREFIX}2020-01-01-1"));
        fs::create_dir_all(&aside).unwrap();
        fs::write(aside.join("leftover.bin"), vec![0u8; 3_000_000]).unwrap();
        // Two that may hold the only copy of what an interrupted save replaced: one with the
        // save's record, one with files under `old`. Neither may be offered for deletion.
        let with_record = root.join(format!("{SET_ASIDE_PREFIX}2020-01-01-2"));
        fs::create_dir_all(&with_record).unwrap();
        fs::write(with_record.join(COMMIT_FILE), b"{}").unwrap();
        let with_old = root.join(format!("{SET_ASIDE_PREFIX}2020-01-01-3"));
        fs::create_dir_all(with_old.join("old").join("pass-1")).unwrap();
        fs::write(with_old.join("old").join("pass-1").join("keyframes.bin"), b"the only copy").unwrap();
        let before = snapshot(&root);
        crate::fsutil::fail_writes_after(Some(0));
        let result = save_new(&root);
        crate::fsutil::fail_writes_after(None);
        let err = result.expect_err("the save fails on the full drive");
        assert!(err.contains("No space left"), "the original error is kept: {err}");
        assert!(err.contains("drive is full"), "{err}");
        assert!(err.contains("a second time before it replaces the old one"), "{err}");
        assert!(err.contains("is free"), "{err}");
        assert!(err.contains("The project on disk is unchanged"), "{err}");
        assert!(err.contains("Save As"), "{err}");
        assert!(err.contains("unfinished-save-2020-01-01-1"), "the leftover folder is named: {err}");
        assert!(err.contains("3 MB"), "with its size: {err}");
        assert!(!err.contains("unfinished-save-2020-01-01-2"), "a folder with a save's record is never offered for deletion: {err}");
        assert!(!err.contains("unfinished-save-2020-01-01-3"), "a folder with old files is never offered for deletion: {err}");
        // Nothing was replaced, no save folder is left, and the leftover stays as it was.
        assert_eq!(snapshot(&root), before, "the project is byte for byte the old one");
        let entries = save_folder_entries(&root);
        assert!(entries.iter().all(|n| n.starts_with(SET_ASIDE_PREFIX)), "no save folder is left: {entries:?}");
        assert_eq!(fs::read(aside.join("leftover.bin")).unwrap().len(), 3_000_000, "the leftover folder is untouched");
        let _ = fs::remove_dir_all(&root);
    }

    /// save-core-2: a first save has no old project, so the sentence speaks of neither one nor
    /// of room for two copies.
    #[test]
    fn a_first_save_on_a_full_drive_claims_no_old_project() {
        let root = temp("full-drive-first");
        crate::fsutil::fail_writes_after(Some(0));
        let result = save_new(&root);
        crate::fsutil::fail_writes_after(None);
        let err = result.expect_err("the save fails on the full drive");
        assert!(err.contains("drive is full"), "{err}");
        assert!(err.contains("is free"), "{err}");
        assert!(err.contains("No project was written"), "{err}");
        assert!(err.contains("Save As"), "{err}");
        assert!(!err.contains("the old one"), "{err}");
        assert!(!err.contains("on disk is unchanged"), "{err}");
        let _ = fs::remove_dir_all(&root);
    }

    /// Finding E (run 5): the swap re-reads a place's old content only when its stamp may have
    /// changed since the record. On a file system with sub-second time stamps an exactly
    /// unchanged stamp (same length, same modification time) proves the content is unchanged, so
    /// a place whose content cannot be read (held by another program) does not stop the swap. On
    /// a coarse file system (whole-second stamps, where a same-slot write leaves the stamp
    /// unchanged) the safe side re-reads, and the held file stops it. Switching the gate off
    /// (always re-read) fails the fine-timestamp half.
    #[cfg(unix)]
    #[test]
    fn e_the_swap_rereads_a_place_only_when_its_stamp_may_have_changed() {
        use std::os::unix::fs::PermissionsExt;
        let root = temp("e-stamp-gate");
        write_files(&root, &old_files());
        let dir = interrupted_save_for_test(&root, PROJECT, &new_files(), &[]);
        let record = match read_commit(&dir) {
            RecordState::Valid(r) => r,
            _ => panic!("no valid record"),
        };
        let place = root.join("pass-1/keyframes.bin");
        let stamp = mtime_ns(&fs::metadata(&place).unwrap());
        let fine = stamp % 1_000_000_000 != 0;
        // The place's content is held (unreadable); its metadata and time stamp are unchanged.
        let mut perms = fs::metadata(&place).unwrap().permissions();
        perms.set_mode(0o000);
        fs::set_permissions(&place, perms).unwrap();
        let result = swap_forward(&root, &dir, &record);
        let mut perms = fs::metadata(&place).unwrap().permissions();
        perms.set_mode(0o644);
        fs::set_permissions(&place, perms).unwrap();
        if fine {
            // Sub-second stamps: the unchanged stamp proves the content; no re-read is needed.
            if let Err(e) = &result {
                panic!("an exactly unchanged stamp needs no re-read: {e}");
            }
            assert_eq!(fs::read(&place).unwrap(), b"new keyframes!!", "the new file is in place");
        } else {
            // Coarse stamps: the safe side re-reads, and the held file stops the swap.
            assert!(matches!(result, Err(Stop::Unreadable(_))), "a coarse stamp re-reads the content");
            assert_eq!(fs::read(&place).unwrap(), b"old keyframes", "nothing was placed");
        }
        let _ = fs::remove_dir_all(&root);
    }

    /// Finding E (run 5), companion: a place whose stamp changed since the record IS re-read —
    /// and when the content is still the recorded old one the swap goes on. (Rewriting the same
    /// bytes updates the modification time; the hash then matches the recorded old content.)
    #[test]
    fn e_a_place_whose_stamp_changed_is_reread_and_accepted_when_the_content_is_old() {
        let root = temp("e-stamp-changed");
        write_files(&root, &old_files());
        let dir = interrupted_save_for_test(&root, PROJECT, &new_files(), &[]);
        let record = match read_commit(&dir) {
            RecordState::Valid(r) => r,
            _ => panic!("no valid record"),
        };
        // Somebody rewrote the place with the SAME bytes: the stamp changed, the content did not.
        fs::write(root.join("pass-1/keyframes.bin"), b"old keyframes").unwrap();
        let result = swap_forward(&root, &dir, &record);
        if let Err(e) = &result {
            panic!("the same old content passes the re-read: {e}");
        }
        assert_eq!(fs::read(root.join("pass-1/keyframes.bin")).unwrap(), b"new keyframes!!", "the new file is in place");
        let _ = fs::remove_dir_all(&root);
    }

    /// The `staged_gone` condition in classify_dest: a place counts as the new content only when
    /// the staged file is GONE (a rename consumed it). Here the old and the new project file are
    /// byte-identical and the project file was never swapped (its staged copy still exists), so
    /// its place must classify as Old and the settle puts the save back. Without the condition
    /// the identical content classifies as New, the project file counts as committed, and the
    /// folder is set aside as unresolvable although every old file is there.
    #[test]
    fn staged_gone_a_place_is_new_only_when_the_staged_file_is_gone() {
        let root = temp("staged-gone-identical-project");
        let old: Vec<(&str, &[u8])> = vec![
            (PROJECT, b"same project"),
            ("pass-1/keyframes.bin", b"old keyframes"),
            ("pass-1/views.bin", b"old views"),
        ];
        let new: Vec<(&str, &[u8])> = vec![
            (PROJECT, b"same project"),
            ("pass-1/keyframes.bin", b"new keyframes!!"),
            ("pass-1/views.bin", b"new views!!"),
        ];
        write_files(&root, &old);
        let dir = interrupted_save_for_test(&root, PROJECT, &new, &[]);
        // A crash mid-swap: the keyframes are swapped (old copy aside), the views' staged copy is
        // lost, and the project file was never swapped — its staged copy still exists.
        let oldcopy = dir.join(OLD_AREA).join("pass-1/keyframes.bin");
        fs::create_dir_all(oldcopy.parent().unwrap()).unwrap();
        fs::rename(root.join("pass-1/keyframes.bin"), &oldcopy).unwrap();
        fs::rename(dir.join("pass-1/keyframes.bin"), root.join("pass-1/keyframes.bin")).unwrap();
        fs::remove_file(dir.join("pass-1/views.bin")).unwrap();
        let settled = settle_save_folders(&root);
        assert!(settled.refused.is_none(), "{:?}", settled.refused);
        assert!(
            settled.notices.iter().any(|n| n.contains("put back")),
            "the save is put back, not set aside: {:?}",
            settled.notices
        );
        assert_eq!(snapshot(&root), expected(&old), "the disk is wholly the old state");
        assert!(save_folder_entries(&root).is_empty(), "nothing is left over: {:?}", save_folder_entries(&root));
        let _ = fs::remove_dir_all(&root);
    }

    // Run 6, third review, point 2: the put-back's early "leave the place alone" fired even when
    // this save had already moved the old file into old/ — between its two renames the place is
    // this save's to restore or to report, not a bystander's.

    /// Point 2, first case: another program writes the place between the two renames and the
    /// second rename then fails. The staged copy is still there, so the unfixed code left the
    /// place alone and reported success — and the old content in old/ was deleted with the
    /// folder. The put-back must report the place as changed (record and old copy stay).
    #[test]
    fn r6_goback_reports_a_place_written_between_the_two_renames_as_changed() {
        let root = temp("r6-goback-between-renames");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        let record = match read_commit(&dir) {
            RecordState::Valid(r) => r,
            _ => panic!("no valid record"),
        };
        // The swap's first rename for the keyframes: the old file into old/.
        let oldcopy = dir.join(OLD_AREA).join("pass-1/keyframes.bin");
        fs::create_dir_all(oldcopy.parent().unwrap()).unwrap();
        fs::rename(root.join("pass-1/keyframes.bin"), &oldcopy).unwrap();
        // Another program writes the place; the second rename then fails and the put-back runs.
        fs::write(root.join("pass-1/keyframes.bin"), b"foreign keys!").unwrap();
        let f = record.files.iter().find(|f| f.path == "pass-1/keyframes.bin").expect("the keyframes entry");
        let result = goback_one(&root, &dir, f);
        assert!(
            matches!(result, Err(Stop::Changed { .. })),
            "a place written between the two renames is reported as changed, not left alone"
        );
        assert_eq!(
            fs::read(root.join("pass-1/keyframes.bin")).unwrap(),
            b"foreign keys!",
            "the foreign bytes are untouched"
        );
        assert!(oldcopy.exists(), "the old copy stays with the record");
        let _ = fs::remove_dir_all(&root);
    }

    /// Point 2, second case: another program deletes a file this save never swapped (no old copy
    /// in old/, the staged copy still there). The put-back must say nothing about it — on the
    /// unfixed code it reported the put-back as failed, kept the record, and the next open
    /// published the save that was reported failed.
    #[test]
    fn r6_goback_says_nothing_about_a_deleted_place_of_a_never_swapped_file() {
        let root = temp("r6-goback-foreign-delete");
        write_files(&root, &old_files());
        let dir = crashed_save(&root);
        let record = match read_commit(&dir) {
            RecordState::Valid(r) => r,
            _ => panic!("no valid record"),
        };
        fs::remove_file(root.join("pass-1/views.bin")).unwrap();
        let f = record.files.iter().find(|f| f.path == "pass-1/views.bin").expect("the views entry");
        let result = goback_one(&root, &dir, f);
        assert!(result.is_ok(), "a deleted place of a never-swapped file says nothing");
        assert!(dir.join("pass-1/views.bin").exists(), "the staged file stays");
        let _ = fs::remove_dir_all(&root);
    }

    /// Run 6, third review, point 3: when the set-aside itself fails, its sentence is carried
    /// both as the refusal and as a notice — save_set must not add a notice the error already
    /// contains. On the unfixed code the same sentence appeared twice in the library error (and
    /// three times in the app, which wraps it once more). Unix only: the obstacle is a project
    /// folder without write permission, so the set-aside rename fails.
    #[cfg(unix)]
    #[test]
    fn r6_a_settle_sentence_is_not_repeated_in_the_error_that_already_carries_it() {
        use std::os::unix::fs::PermissionsExt;
        let root = temp("r6-notice-not-repeated");
        write_files(&root, &old_files());
        // An interrupted save that can neither be finished nor put back (a staged file lost, its
        // place written by somebody else), so the settle must set the folder aside.
        let dir = crashed_save(&root);
        fs::remove_file(dir.join("pass-1/views.bin")).unwrap();
        fs::write(root.join("pass-1/views.bin"), b"foreign views!").unwrap();
        // The set-aside cannot run: the project folder is read-only. Its sentence is then both
        // the refusal and a notice.
        let mut perms = fs::metadata(&root).unwrap().permissions();
        perms.set_mode(0o555);
        fs::set_permissions(&root, perms).unwrap();
        let result = save_new(&root);
        let mut perms = fs::metadata(&root).unwrap().permissions();
        perms.set_mode(0o755);
        fs::set_permissions(&root, perms).unwrap();
        let err = result.expect_err("the save refuses while the record cannot be set aside");
        let count = err.matches("may hold files of two saves").count();
        assert_eq!(count, 1, "the sentence appears exactly once, not once per layer: {err}");
        let _ = fs::remove_dir_all(&root);
    }

    // ------------------------------------------------------------- the first save of an older folder

    /// The project file of an older folder (`project.json`), before and after an edit.
    fn legacy_project(notes: &str) -> crate::project::ProjectFile {
        crate::project::ProjectFile {
            format: crate::project::FORMAT_VERSION,
            name: "Old".into(),
            reference_pass: Some(1),
            next_pass_id: 2,
            passes: vec![],
            outputs: vec![],
            settings: serde_json::json!({}),
            notes: notes.into(),
            merged_table_cut: None,
            other: serde_json::Map::new(),
        }
    }

    /// An older folder: `project.json` and one pass's keyframes.
    fn write_legacy(root: &Path, notes: &str) {
        fs::write(
            root.join(crate::project::LEGACY_PROJECT_FILE),
            serde_json::to_string_pretty(&legacy_project(notes)).unwrap(),
        )
        .unwrap();
        write_files(root, &[("pass-1/keyframes.bin", b"old keyframes")]);
    }

    /// The FIRST save of an older folder: the pass file, the new `.scancraft` file, and the moved
    /// stub over `project.json`.
    fn legacy_first_save(root: &Path) -> Result<(), String> {
        save_set(root, || Ok("Old.scancraft".to_string()), || {
            atomic_write(&root.join("pass-1/keyframes.bin"), b"new keyframes").map_err(|e| e.to_string())?;
            crate::project::save_project_file_carrying(root, &legacy_project("edited"), None).map_err(|e| e.to_string())?;
            Ok(())
        })
        .map(|_| ())
    }

    /// Child entry of the legacy kill matrix (see `kill_child_entry`): with
    /// `SCANCRAFT_SAVE_KILL_DIR` and `SCANCRAFT_SAVE_KILL_AT` set, runs the first save of an older
    /// folder on that folder with the stop hook armed at that operation (the process exits 86
    /// there, as a killed save). Exits 42 when the save completed, 43 when it failed. Does nothing
    /// in a normal test run.
    #[test]
    fn legacy_kill_child_entry() {
        let Ok(dir) = std::env::var("SCANCRAFT_SAVE_KILL_DIR") else { return };
        let at: u64 = std::env::var("SCANCRAFT_SAVE_KILL_AT").expect("SCANCRAFT_SAVE_KILL_AT").parse().expect("a number");
        let root = PathBuf::from(dir);
        arm_op_hook(Some(at), true);
        match legacy_first_save(&root) {
            Ok(_) => std::process::exit(42),
            Err(e) => {
                eprintln!("the save failed instead of being killed at operation {at}: {e}");
                std::process::exit(43);
            }
        }
    }

    /// How many operation boundaries one clean legacy first save has (the matrix sweeps them all).
    fn legacy_clean_save_ops() -> u64 {
        let root = temp("legacy-count");
        write_legacy(&root, "old notes");
        arm_op_hook(None, false);
        legacy_first_save(&root).unwrap();
        let total = op_count();
        arm_op_hook(None, false);
        let _ = fs::remove_dir_all(&root);
        assert!(total > 20, "a legacy save has many operations, got {total}");
        total
    }

    /// The first save of an older `project.json` folder, killed at every operation, then opened
    /// every way (the folder, its `project.json` file): wholly old or wholly new, never a stub
    /// naming a project file that is not there. The record, where one exists, swaps the project
    /// file after every other file but the stub, and the stub last. (Review finding: the record
    /// moved the project file behind the stub, so a crash between the two renames left a stub
    /// whose project file did not exist, and neither way of opening found the project.)
    #[test]
    fn a_legacy_first_save_killed_at_every_operation_opens_wholly_old_or_wholly_new_every_way() {
        let total = legacy_clean_save_ops();
        let exe = std::env::current_exe().unwrap();
        // The two whole states, from an unkilled save beside an untouched folder.
        let new_state = {
            let root = temp("legacy-new");
            write_legacy(&root, "old notes");
            legacy_first_save(&root).unwrap();
            let s = snapshot(&root);
            let _ = fs::remove_dir_all(&root);
            s
        };
        for at in 0..total {
            let root = temp(&format!("legacy-kill-{at}"));
            write_legacy(&root, "old notes");
            let old_state = snapshot(&root);
            let status = Command::new(&exe)
                .args(["--exact", "fsutil::save::tests::legacy_kill_child_entry", "--nocapture", "--test-threads=1"])
                .env("SCANCRAFT_SAVE_KILL_DIR", &root)
                .env("SCANCRAFT_SAVE_KILL_AT", at.to_string())
                .status()
                .expect("the child runs");
            match status.code() {
                Some(86) => {}
                Some(42) => panic!("operation {at}: the child was not killed (fewer operations than the {total} counted)"),
                Some(43) => panic!("operation {at}: the child's save failed instead of being killed"),
                other => panic!("operation {at}: unexpected exit status {other:?}"),
            }
            // Opened before any settle, by the folder and — when it is there — by its
            // project.json file (mid-swap of the stub the file is momentarily absent, moved into
            // the save folder's old/ area; the folder and the .scancraft file are always there,
            // and a file that does not exist cannot be picked in the dialog either): a project
            // must be found every way that exists.
            crate::project::locate(&root)
                .unwrap_or_else(|e| panic!("operation {at}: the folder does not open: {e}"));
            let legacy = root.join(crate::project::LEGACY_PROJECT_FILE);
            if legacy.is_file() {
                crate::project::locate(&legacy)
                    .unwrap_or_else(|e| panic!("operation {at}: {} does not open: {e}", legacy.display()));
            }
            // The record, where one exists, orders the project file after every other file but the
            // stub, and the stub last.
            for name in save_folder_entries(&root) {
                if let Ok(bytes) = fs::read(root.join(&name).join(COMMIT_FILE)) {
                    let record: CommitRecord = serde_json::from_slice(&bytes).expect("the record parses");
                    let paths: Vec<&str> = record.files.iter().map(|f| f.path.as_str()).collect();
                    let project_at = paths.iter().position(|p| *p == "Old.scancraft").expect("the project file is recorded");
                    assert!(
                        paths[..project_at].iter().all(|p| *p != crate::project::LEGACY_PROJECT_FILE),
                        "operation {at}: the stub is swapped before the project file: {paths:?}"
                    );
                    assert_eq!(
                        paths.last(),
                        Some(&crate::project::LEGACY_PROJECT_FILE),
                        "operation {at}: the stub is not last: {paths:?}"
                    );
                }
            }
            // The open settles the record: wholly old or wholly new, never mixed, never refused.
            let settled = settle_save_folders(&root);
            assert!(settled.refused.is_none(), "operation {at}: the open refused: {:?}", settled.refused);
            let after = snapshot(&root);
            assert!(after == old_state || after == new_state, "operation {at}: a mixed project after the open");
            // Saving works again from then on.
            legacy_first_save(&root).unwrap_or_else(|e| panic!("operation {at}: the next save failed: {e}"));
            assert_eq!(snapshot(&root), new_state, "operation {at}: the next save did not give the new state");
            let _ = fs::remove_dir_all(&root);
        }
    }
