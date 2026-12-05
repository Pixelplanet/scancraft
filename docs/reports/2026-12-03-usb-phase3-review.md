# Review of USB phase 3 after the merge (2026-12-03)

Scope: `d346106..f2e07b9` on `dev` (`039589a` driver phase 3, `0487372` docs, `4dd99d5` review
fixes, `4fa5cfa` in-band frame counter + app script steps, two `test(ui)` commits). Read-only review
by the desktop session: four lenses (Windows FFI/COM lifetimes, stream lifecycle, protocol/data,
app integration/privacy) plus a completeness pass; every finding was checked again by a separate
reviewer who tried to refute it. 12 distinct findings held (3 medium, 9 low), 1 was refuted, none
is high. One medium and one low were raised twice and are listed once; an earlier count that
included both repeats said 4 medium, 10 low. No serial number, user name or private path was found
in the diff.

Most findings sit in `crates/scancraft-driver-revopoint/src/usb/windows.rs`, which only builds on
Windows and has no automated lifecycle tests: fixes there need the scanner to verify.

## Medium

1. **A source that fails at once is reopened with no pause** (`usb/windows.rs:497-506`, `:604-611`).
   Every `read_frame` error ends the read loop as `Ended::Stalled`, and that arm goes straight back
   into `session.run`; only a failed open sleeps `REOPEN_DELAY`, although the constant's comment
   says it is for "a failed or stalled stream source". When the first `ReadSample` fails right away
   (DSP reload after a format switch, another program holding the camera, an unplugged device) the
   thread opens, starts and shuts the UVC stream about 3-4 times a second until Stop, with a warning
   line each time. Fix: sleep `REOPEN_DELAY` on the `Stalled` arm too (a watchdog stall has already
   waited 8 s, an immediate error has not).
2. **The `connect` script step picks a random device** (`apps/scancraft/src/dev.rs:473`,
   `app.rs:1159-1161`, `crates/scancraft-driver/src/registry.rs:10`, `:38-51`). The registry keeps its
   drivers in a `HashMap`, the simulator is always registered and always found, and `connect`
   takes `discovered[0]`. A hardware check script can therefore run entirely on the simulator and
   look like a pass. Fix: a stable order (real scanners first) or a `connect:<name or transport>`
   argument, and the script should say which device it connected to.
3. **`disconnect` then `quit` does not wait for the stop sequence** (`app.rs:1207-1219`, `:4017-4036`,
   `dev.rs:622-625`). `disconnect()` takes the connection and spawns the stop and the disconnect as
   untracked tasks; `shutdown()` then finds no connection and returns at once, so the runtime is
   dropped while emitters-off, `close_stream_all` and the stream stop may still run. Over USB
   `turn_off_emitters` alone is five shell round trips. This is the HANDOFF §3 rule ("always end
   streams via stop/close"). Fix: keep the handles of those tasks and let `shutdown()` wait for
   them with its 3 s bound.
4. (Same cause as 1, found by a second lens: listed once.)

## Low

- **The USB stop no longer waits for the reader** (`usb/windows.rs:383-407`, since `4dd99d5`).
  `StopGuard::drop` starts a detached thread; `stop_stream` / `shut_down_stream` / `disconnect`
  return, and the scanner lock is released, about 0.4 s before the source is stopped (longer if
  Stop does not end the read). `examples/mode_check.rs:184-213` calls `std::process::exit` right after
  `disconnect()`, so it can end the process mid-`ReadSample`. A quick reconnect can hit "is Revo Scan
  or another program using the scanner?". Fix: let the stop thread signal completion and wait for
  it (bounded) off the async runtime, e.g. with `spawn_blocking`, before releasing the lock.
- **Stall recovery relies on the read after the watchdog's Stop returning an error**
  (`usb/windows.rs:451-506`). The `Ok(None)` / `Ok(Some)` arms never look at `stalled`, and the
  watchdog thread has returned; if that read comes back as an empty sample the loop reads a stopped
  source with no watchdog left. Never triggered live (capture note §2.5). Fix: check `stalled` in
  every arm.
- **An unplug mid-stream is never reported, and control is dead after a replug**
  (`usb/windows.rs:203`, `:346-353`, `:603-612`). The reader reopens the camera every 500 ms forever;
  after a replug (the scanner reboots) frames flow from an unconfigured scanner while every control
  command fails through the stale `IKsControl`. Fix: count failed reopens and end the stream with a
  device error the app shows ("scanner unplugged: reconnect").
- **The no-frame hint can name the wrong reason** (`usb/windows.rs:589-590`, `:607-609`,
  `device.rs:310-316`): it is cleared only when `open_depth` starts, not when a later open succeeds,
  and an old reader thread can write it after the next stream cleared it. The 20 s error then names
  an old open error and drops the "restart the scanner" advice.
- **`KsXu::set` retries refused shell blocks for 5 s** (`usb/windows.rs:296-321`, `usb/shell.rs:57-103`).
  Shell blocks are `printf %s '<piece>' >> script` appends, not idempotent; if a refused block did
  run on the device (unknown, capture note §2.3 [I]) the retry appends it twice and the CGI runs a
  corrupted register write as root. The helper is protected by its read-back, long-command scripts
  are not. Fix: read the script back (or its length) before `sh`, as for the helper.
- **Script steps do not wait for discovery, connect or preview start** (`dev.rs:244`). The step gate
  checks `busy`, proposals and capture, not `discovering` / `connecting` / `preview_starting`; the
  next step runs after about 0.5 s and silently does nothing. The documented command without
  `wait:` steps only works by luck.
- **HANDOFF §3 has no USB recovery** (`docs/HANDOFF.md:289-292`): the only documented restart is
  `tools/scanner/scanner_reboot.sh <ip>` over Wi-Fi; `Control::reboot` (`control.rs:236`) has no
  caller and nothing sends `sync; reboot` through selector 7. With Wi-Fi off, a hung media server
  leaves only a power cycle.
- **Docs disagree on whether the app was tried over USB**: the capture note §2.6, the AGENTS.md
  session log, HANDOFF §1 and `usb-transport.md` say a scripted app run worked; AGENTS.md "Status",
  the capture note §3 and HANDOFF §5 still say it was not tried.
- **No automated test covers the USB stream lifecycle**: `windows.rs` has two unit tests (symbolic
  link parsing, a stored packet); `StopGuard`, `Session::run`, the reopen loop and `KsXu` call Media
  Foundation directly with no seam for a fake, and the pool's Linux sandboxes do not compile the file.

## Refuted

- COM objects released on threads that never joined the MTA: true in the code, but harmless in
  practice (the objects are free-threaded and the MTA is implicit).
- (Not a refutation: the `KsXu::set` retry was also raised by a second lens as a hypothesis; it
  is listed once above.)
