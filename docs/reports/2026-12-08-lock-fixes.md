# Project lock on this PC: review fixes (chain lock-fix)

Date: 2026-12-08. Branch `agent/j-20261208-110708-cf5a`, from `agent/night-1207`. Findings of the independent review of
`docs/reports/2026-12-07-reopen-review-fixes.md` (§1: `Liveness::Unverifiable`, same-PC Take Over). Each was checked
against the code first.

## Verdicts

| # | Finding | Verdict |
| --- | --- | --- |
| 1 | A crash-left lock whose PID now belongs to a service / elevated process cannot be opened from the app | **Fixed** (holds: `process_alive` counted access-denied as alive, `process_started_ms` was `None`, so `liveness_from(true, Some(start), None)` = `Unverifiable`; `open_project` only asked for `may_be_taken_over()` = another host, so the user got an error with no way on) |
| 2 | The new lock tests depend on PID 4 being unreadable and fail elevated | **Fixed** (holds: elevated, PID 4 is readable, so liveness becomes Dead). No test uses a real foreign PID any more |
| 3 | `object.bin` v5 is not readable by v4 readers | **Not a problem, no code change.** v4 existed only on dev (never released) and a v4 file would be recomputed anyway: the `kf_key` hash includes `MASK_VERSION`, so a mask file of another version is not matched and the labels are rebuilt |

## What changed

`crates/scancraft-io/src/lock.rs`
- `ProcessProbe { alive, started_ms, exe_name }`: what the system tells about a process id. `liveness_from(&probe, recorded_start, scancraft_names)` is
  the pure decision (tested on Linux):
  - not there -> `Dead`; both start times readable -> compared (>1 s apart = reused id = `Dead`, as before);
  - start time not comparable (process cannot be opened, or the lock names none): if the program name is known and is not `scancraft.exe`
    (any case) or the running program's own file name (renamed build) -> **`Dead`** (the id was reused);
  - a ScanCraft (by name) with a recorded start time that cannot be read, or an unnamed one -> `Unverifiable`; no recorded start -> `Alive`.
- `Owner::liveness_with(&probe)` (injectable) and `Owner::liveness()` (= the system's probe). `scancraft_exe_names()`.
- Windows `probe_process`: `OpenProcess`; invalid parameter -> gone; **other failure (access denied) -> `CreateToolhelp32Snapshot` +
  `Process32FirstW/NextW`** (needs no access right): absent -> gone, found -> program name, snapshot failure -> unnamed (kept as alive, conservative).
  Unix: `kill(pid, 0)` as before, no name.
- Test hook `override_probe(..)` (`#[doc(hidden)]`, thread-local, restored by a guard) behind `liveness()` / `process_alive()`: the app tests in
  another crate drive the same decision without a real process. It only changes the calling thread.
- `Owner::lock_question_applies()` = another host or `Unverifiable`; `may_be_taken_over()` stays "another host".
- `Cargo.toml`: windows-sys feature `Win32_System_Diagnostics_ToolHelp`.

`crates/scancraft-io/src/lib.rs`: `locked_message` for `Unverifiable` no longer blames another Windows user: "A ScanCraft process with that id runs on this
computer but cannot be checked, so the project is not taken over. If ScanCraft is not running (for any user), delete <lock file>".

`apps/scancraft/src/app_project.rs`, `ui_shell.rs` (the lock question):
- `open_project` shows the lock question for `lock_question_applies()`. For a ScanCraft on this PC that cannot be checked, **Take Over is disabled**
  (`lock_prompt_take_over_allowed()`), the message says why ("Take Over is not offered ... delete <lock file>"); Open Read-Only and Cancel work.
  `take_over_and_open` itself refuses too, and `take_over_from` still refuses `Alive | Unverifiable`.
  The button has no hover tip (`kit::Actions` has no tip for the destructive button, outside this task's files): the reason is in the message.
- Workdir recovery / leftovers / `discard` keep treating anything but `Dead` as in use (unchanged code, new test).

Not done: creation time of an unopenable process via `NtQuerySystemInformation(SystemProcessInformation)`. The name check covers the crash +
reboot case (a service is not ScanCraft); a reused id that now belongs to *another user's ScanCraft* stays `Unverifiable`, with the delete-by-hand
message. It needs undocumented-ish structures and an unsafe parse of a variable-length buffer; judged not worth the risk.

## Tests

Linux (`cargo test --release -p scancraft-io`, `-p scancraft --bin scancraft -- lock`):
- `lock::what_holds_the_process_id_decides_the_liveness` (every probe case, with and without recorded start time, name case-insensitive, renamed exe),
  `owner_liveness_follows_the_probe_not_the_pc`, `an_unreadable_scancraft_on_this_pc_is_never_taken_over` (acquire, `take_over_from`,
  `check_not_held_by_other`, wording), `a_crash_left_lock_whose_id_a_service_took_is_taken_over`.
- `workdir::a_leftover_whose_id_a_service_took_is_an_orphan_but_an_unreadable_scancraft_is_in_use`.
- app: `a_scancraft_of_another_user_on_this_pc_keeps_its_lock_and_asks_without_take_over` (question shown, Take Over disabled and refusing, message,
  Cancel, Open Read-Only, lock stays), `a_lock_whose_process_id_a_service_has_taken_is_taken_over_without_a_question`.
- The old tests (`an_unreadable_process_on_this_pc_is_never_taken_over`, `a_process_of_another_user_on_this_pc_keeps_its_lock_without_a_question`) are
  replaced; they used PID 4 / 1.
- Mutation check (working copy, name check disabled in `liveness_from`): `a_crash_left_lock_whose_id_a_service_took_is_taken_over`, `owner_liveness_follows_the_probe_not_the_pc` and `what_holds_the_process_id_decides_the_liveness` fail; restored, all pass.
- Old-code check: the service-id tests need `liveness_from` to look at the name; on the previous code they would find `Unverifiable` (lock refused,
  question not shown for same-host owners). The old code has no probe hook, so the tests do not compile against it; the decision they pin is the finding itself.

## Windows (to run on a real PC, once normal and once elevated)

Compiles here: `cargo check -p scancraft-io --tests --target x86_64-pc-windows-msvc` passes. The app crate cannot be checked for Windows on this worker: a C dependency's build script needs `lib.exe` (cc-rs: `failed to find tool "lib.exe"`). The app-side changes are plain Rust with no Windows-specific code.

```
cargo test --release -p scancraft-io lock
cargo test --release -p scancraft-io workdir
cargo test --release -p scancraft --bin scancraft -- lock
```
All of them use stubs for foreign processes, so they must pass in both modes. Manual check of the real probe (the code that cannot run on Linux):
1. Start ScanCraft, open a project, kill ScanCraft in Task Manager (lock stays). Reboot is not needed: edit `.scancraft.lock` and put `"pid"` of a
   service (e.g. the `Winmgmt`/`svchost.exe` id from Task Manager, `"process_started_ms": 5000`), host = this PC's name. Open the project unelevated:
   expect no question, "taken over from ..." in the status (the process cannot be opened, the snapshot names `svchost.exe`).
2. Same with the pid of the real running ScanCraft of another Windows user (second user, "Run as"): expect the question with Take Over disabled.

## Verification numbers

`cargo test --release -p scancraft-io -p scancraft` on Linux: scancraft 462 passed, 0 failed, 15 ignored; scancraft-io 78 + 1 passed, 0 failed (1 ignored doc/real-data).
No new compiler warnings (the one remaining, `connect_lock` unused in `scancraft-driver-revopoint`, is old and outside this task). Full workspace test not run: only `scancraft-io` and the app changed.

## Review fixes

- **Finding 1 (medium) — fixed.** Held. `IoError::Locked` is also built with a bundle's working folder as `path` (`workdir.rs` `recover` / `discard`), and the reworded
  message named `path` unconditionally after "delete", so an unverifiable owner of a leftover working folder would have told the user to delete unsaved edits.
  `locked_message` (`scancraft-io/src/lib.rs`) names a path to delete only when it is a lock file (`*.lock` or `FOLDER_LOCK_FILE`, as before); otherwise it says
  "Close ScanCraft there, then try again.". New test `lock::the_locked_message_never_says_to_delete_a_working_folder` (working-folder path: no "delete"; lock-file path: "delete <path>").
- **Finding 2 (low) — not changed, noted.** `app.rs::orphaned_captures` still calls `process_alive`, which counts an unopenable process that the snapshot finds as running.
  After a reboot a staging folder `<pid>-<ms>` whose pid a service took is therefore not offered for recovery (same bug class, outside this task's scope, not a regression).
  A later `process_may_be_scancraft(pid)` helper (program-name check, like `liveness_from`) would close it.
- The `cargo test --workspace` gate's failure was `sccache: Compile terminated by signal 9` while compiling the `scancraft-splat` test `export_roundtrip` (thin-LTO test build killed,
  most likely out of memory on this 7 GB sandbox); no test failed and the crate is untouched. Re-run with `-j2`: `scancraft-io` 79 passed; app tests filtered on `lock` / `open_project` / `take_over` passed.
