# Fixes: starting, stopping and closing the scanner

Job `audit-fix-device`, 2026-12-24, on the findings of `2026-12-23-audit-device.md` (numbers of its final
list). Start commit `46057e8`. No scanner, no Windows and no screen here: everything below was proven with
a fake scanner on localhost (Wi-Fi: control and media over HTTP; USB: the driver's shell and HID commands
on a fake extension unit). What only the real device can show is in section 5.

## 1. What changed

| # | Before | Now | Test (all fail on `46057e8` unless noted) | Commit |
|---|---|---|---|---|
| 1 | The capture's stop on the way to closing started a live preview; the quit gave up after 8 s and dropped its stream | From the first close request on no preview starts by itself; it starts when the user cancels the close. A quit calls a running start off and waits for it and its stop, at most 60 s (`SCANNER_STOP_WAIT`), also at a logoff | app `closing_during_a_capture…`, `a_live_preview_held_back…`, `a_quit_waits_for_a_starting…` | b0c2f6c |
| 2 | "Capture stopped" after up to 63 s although no message arrived | One try of 1 s per message, then the missing ones again for 8 s, `close_stream_all` last: about 16 s for a scanner that answers nothing. The driver returns an error when a message that switches the light off was not taken, keeps the stop owed and sends it again at the next stop, start, disconnect or connection. The app says "The scanner did not confirm the stop: its light may still be on" with what to do, in the status line, over the picture and before the window closes, and starts no preview on top | driver `stop_tests` (3), app `a_stop_nobody_took…`, `a_quit_whose_stop…` | 5b0796c, 89a5d79, e8ff3f2 |
| 3 | Windows' idle sleep cut a running stream | `SetThreadExecutionState` (system only, the screen may go dark) while a stream starts, runs or stops; let go when it is over, also with the window minimised, and when the program ends | app `windows_stays_awake_only…` (new function, cannot run on the old code) | 4717de8 |
| 4 | A crash left a lock that refused every start for 20 min | The lock names its process with its start time and PC; it is taken over when that process is gone. Never from a living process, another PC, or when it cannot be told (then as before: 20 min) | driver `scanner_lock` tests, `a_start_takes_the_lock…` | 3862dce |
| 5 | Disconnect or quit of an idle connection ended another program's stream | A stop is sent only when a stream of this connection is open or its stop is owed | driver `an_idle_connection_leaves…` | ee9113a |
| 6 | The driver closed a live stream when nobody took its frames | It reads on and throws the frames away until the stop; after 30 s it ends the stream itself, with the stop sequence | driver `a_stream_nobody_reads…` (2) | ee59ab8 |
| 7 | "The scanner is restarting" although nothing arrived, or it was busy | `sync` must be answered; `reboot` may lose its answer, but "busy" or a refusal is an error | driver `a_restart_that_reached_nobody…` | e1e4883 |
| 8 | Stop during a start: the light came on, then two stops | The start checks for the Stop before anything is sent, before the media stream opens, after the first frame and before each setup message. A stream that was opened still gets its first frame and one full stop. No "Capture failed" for it | driver `a_start_that_is_called_off…`, app `stop_during_a_start…` | af91c21, 4b13013, f39d817 |
| 9 | A logoff while a stop ran found nothing to stop | Running stops count as streaming; the session end waits for them, also after Disconnect | app `a_session_end_waits…` | 4aea63c |

Pause was refuted by the audit's check and is unchanged: it sends nothing (the sweep checks that).

The app tests run the app's real main loop, window requests included, on the real driver and the fake
scanner. They were run on `46057e8` as well (with the few lines removed that name new functions): seven
of seven failed, each for the reason in the table.

## 2. Normal starts and stops are unchanged

`request_sequence_tests.rs` compares with `tests/fixtures/request_sequences.txt`, recorded with the driver of
`46057e8`: preview, stop, scan, stop, preview again, and a scan over a running preview, for every light and
tracking pair the POP 4 scans in, with and without colour, over Wi-Fi and the fake USB link (336 sections).
Every request is the same in the same order; on a quiet machine the times agree within 30 ms
(`SCANCRAFT_SEQUENCE_TOLERANCE_MS=30`), in normal test runs only the driver's own pauses are checked.

What is different on purpose: the app's Disconnect and quit used to send the stop sequence two or three
times, now once.

## 3. The sweep

Each request of each action gets a fault, once or from there on: the connection fails, the scanner refuses
the command (`-1`), is busy (503), never answers, or answers after 2.5 s. Checked in every case: the call
ends in its limit; no stream is closed without a try to stop it; no stream, stop task or scanner lock is
left; when the light may still be on (a stream was opened and not all four messages were taken) the call
returns an error and the app says it; the next connection switches the light off.

The whole sweeps are ignored tests (8 and 12 minutes). A short form runs with the normal tests; all tests added
here take 113 s together (driver 63 s, app 50 s).

### Driver (`sweep_tests::the_whole_sweep`)

1466 cases, none went wrong.

| Link | Call | Cases | Light not confirmed off, and said so | Longest call (fault) | Longest disconnect after it |
|---|---|---|---|---|---|
| Wifi | StartPreview | 211 | 63 | 55.1 s (Late(2.5s)) | 15.0 s |
| Wifi | StartScan | 211 | 63 | 55.1 s (Late(2.5s)) | 15.0 s |
| Wifi | StopPreview | 51 | 16 | 18.5 s (Hangs) | 15.0 s |
| Wifi | StopScan | 51 | 16 | 18.5 s (Hangs) | 15.0 s |
| Wifi | PreviewToScan | 261 | 79 | 57.8 s (Late(2.5s)) | 15.0 s |
| Wifi | PauseResume | 11 | 4 | 0.0 s (none) | 15.0 s |
| Wifi | Disconnect | 51 | 16 | 18.5 s (Hangs) | 15.0 s |
| Usb | StartPreview | 177 | 13 | 35.2 s (Hangs) | 10.1 s |
| Usb | StartScan | 177 | 13 | 35.3 s (Hangs) | 10.1 s |
| Usb | StopPreview | 25 | 4 | 10.1 s (Fails) | 10.1 s |
| Usb | StopScan | 25 | 4 | 10.1 s (Fails) | 10.1 s |
| Usb | PreviewToScan | 185 | 8 | 28.2 s (Hangs) | 10.1 s |
| Usb | PauseResume | 5 | 1 | 0.0 s (none) | 10.1 s |
| Usb | Disconnect | 25 | 4 | 10.1 s (Fails) | 10.1 s |

"Hangs" over USB: the command is taken and nothing answers. DSP messages have no answer over USB, so
"confirmed" only means there that Windows took the write.

### App (`scanner_tests::the_whole_sweep`), Wi-Fi

1170 cases, none went wrong.

| Action | Cases | App warned about the light | Longest action (fault) | Longest quit after it (fault) |
|---|---|---|---|---|
| Preview | 210 | 84 | 70.0 s (Hangs) | 29.2 s (Late(2.5s)) |
| StopPreview | 50 | 23 | 18.5 s (Hangs) | 30.2 s (Hangs) |
| Capture | 260 | 108 | 70.2 s (Hangs) | 29.3 s (Late(2.5s)) |
| StopCapture | 260 | 108 | 18.5 s (Hangs) | 29.2 s (Late(2.5s)) |
| Pause | 10 | 5 | 0.4 s (Refused) | 30.2 s (Hangs) |
| Disconnect | 50 | 23 | 33.5 s (Hangs) | 0.2 s (Refused) |
| QuitDuringPreviewStart | 280 | 92 | 2.6 s (Refused) | 57.6 s (Hangs) |
| QuitDuringCapture | 50 | 23 | 0.0 s (Refused) | 33.7 s (Hangs) |

(For the two quits the action is only what comes before the window is closed.)

A scanner that answers every message after 2.5 s takes its stop but is reported as unconfirmed, because each
try waits at most 2 s: a false alarm on the safe side.

**Limits the sweep checks:** in the driver a start 60 s (20 s for the first frame, the requests around it, the
stop of a failed start) and a stop or disconnect 20 s. In the app a start 80 s, a stop or disconnect 40 s (it may
first wait for a stop asked for before it), a quit 60 s for the scanner, plus the time the user takes to read the
warning (at most 60 s).

## 4. Not covered

- A forced end of the process (Task Manager, power loss, Windows' "Shut down anyway" after its own limit)
  still cuts a stream. At a logoff Windows itself decides how long it waits.
- Closing a laptop's lid or choosing Sleep still sleeps; only the idle sleep is held off.
- A silent stream is still given up and reconnected by the Wi-Fi reader as before, without a stop of its own;
  the stop follows from the app.
- A program that drops a `RevopointDevice` without `disconnect` still cuts its stream (the app never does).
- While a stop is unconfirmed, the warning over the picture showed on the Connect and Scan stages only
  (second review, finding 1: fixed — it shows on every stage now, and a preview's unconfirmed stop
  says it in the status line too; a preview stop sent no event before).
- A preview start is not called off when a capture takes over: the normal sequence stays as it was.
- Restart over Wi-Fi does not check the scanner lock (only USB does), as before.
- `usb/windows.rs` was only compiled (`cargo check --target x86_64-pc-windows-gnu`), not run.
- Dependencies: no new package and `Cargo.lock` is unchanged, but `scancraft-io` (this workspace) moved from the
  driver's test dependencies to its normal ones, for the process check of its project locks, and the app's
  `windows-sys` got the feature `Win32_System_Power`.
- The new trait method (`ScannerDevice::set_start_cancel`, with a default) is in
  `scancraft-driver/src/traits.rs`, where the trait is; the brief named `lib.rs`.
- The session log in `AGENTS.md` was outside the allowed files for the first review and has no entry for
  it; the second review's brief allows one line, added with its commits.

## 5. Checks on the real scanner

Safest first; one client at a time, nothing killed while it streams (HANDOFF section 3). Stop and write down what
happened when a step does not do what it says; restart the scanner (`sync`, `reboot` or the power button) before
going on.

1. **Normal use, Wi-Fi then USB.** One start and stop per scan mode (Full-field HD, VCSEL Rapid,
   Hybrid HD, Cross Lines, Single Line, each with its tracking): connect, preview, capture 10 s, Stop,
   preview again, Disconnect. Look at: the light goes off at each stop as fast as before; the log has
   one stop sequence per stop and no "stop sequence … again" (that line means a stop did not get
   through and was tried once more). Stop if the light stays on or the preview does not come back.
2. **Idle connection.** Connect in ScanCraft, wait for the live preview, press Stop Preview, wait
   until the light is off, then Disconnect. The log shows exactly one stop sequence, the one from
   Stop Preview; the Disconnect sends none. **Never connect beside another program's running
   capture** (Revo Scan streaming): the connect itself sends control requests (serial number,
   calibration downloads, IMU status) and the preview starts by itself after a connect, so the
   start sequence would go into the other program's stream — over USB those requests may not run
   during another program's stream at all (HANDOFF section 3 names this as a cause of a hung media
   server). That an idle connection leaves another program's stream alone is covered by the
   fake-scanner test `an_idle_connection_leaves_another_programs_stream_alone` (driver), not by a
   live check.
3. **Close during a capture**, "Quit without saving". The light goes off once and does not come on
   again; the window closes within a few seconds.
4. **Close within 1 s after Connect** (preview starting). "Closing ScanCraft" shows until the first
   frame is there, then the light goes off. Must be gone within 60 s.
5. **Stop during a start**, Full-field HD, then Cross Lines: press Stop within 1 s after Start, again
   at about 3 s, and once with colour on. The status goes to "Capture stopped"; the lasers never
   light up. Then start a normal capture: it must work. Stop if its first frame does not come.
6. **Idle sleep** (needs an administrator prompt for the power setting). Set Windows to sleep after
   1 min, run a preview for 3 min without touching the PC: it stays awake (`powercfg /requests` lists
   ScanCraft under SYSTEM). Stop the preview: it sleeps. Repeat with the window minimised.
7. **Crash with a lock file left behind.** With ScanCraft closed, put a lock file naming an ended
   process into the temp folder (`%TEMP%\scancraft-scanner.lock`, first line
   `ScanCraft streaming POP 4 … (pid <ended pid>)`), then start ScanCraft and preview: the start
   takes the dead lock over and runs at once. (An earlier version of this check ended ScanCraft in
   the Task Manager with the preview stopped — that proves nothing, because no lock file exists
   then. Never end ScanCraft while it streams.)
8. **Restart Scanner** from the Wi-Fi form once with the scanner on, once with its Wi-Fi out of
   reach: the second must say that it failed.
9. **Logoff during a preview** (Full-field only), before the lost-Wi-Fi check: the light goes off
   before the desktop is gone.
10. **Lost Wi-Fi, last, never with a laser mode** unless a hand is on the power button. During a
    Full-field preview switch the **PC's** Wi-Fi off and press Stop. Within 20 s the app says that
    the light may still be on. Wi-Fi on again, Disconnect: the light goes off and the status says
    "Disconnected". If the light stays on after that, restart the scanner. Then the same once while
    on the **Clean** stage (the preview runs on; the alert must show there too).

## 6. Second review

An independent review of the fixes above found thirteen points (its numbers). Each was fixed with a
test that fails without the fix; the check "rule off, test fails" was done by stashing the fix and
rerunning the test. No scanner, no Windows here, as above.

| # | Finding | Fix | Test (fails without the fix) | Commit |
|---|---|---|---|---|
| 1 | The "light may still be on" alert showed only on Connect and Scan; a preview stop sent no event | The alert is drawn on every stage; a preview stop sends `DeviceEvent::PreviewStopped` and the status line says the warning | app `an_unconfirmed_stop_alerts_on_every_stage`, `a_preview_stop_nobody_took_is_said_on_every_stage` | b2dce75 |
| 2 | Scanner A's unconfirmed stop still warned after scanner B was used and stopped correctly | The warning belongs to its scanner (map serial → shown name, never the serial); B's stop clears only B's entry; the quit question names the scanner and appears only while a stop is really open | app `an_unconfirmed_stop_belongs_to_its_scanner` | 9e20392 |
| 3 | A failed preview start with the window minimised held Windows awake until a drawn frame | `logic` polls the device events while hidden, so the start ends and the KeepAwake hold ends without a drawn frame | app `a_failed_preview_start_while_minimised_lets_the_pc_sleep_again` | 72330b8 |
| 4 | Closing a minimised window skipped the close flow (eframe runs only `logic`) | `logic` cancels the close, brings the window forward and lets the drawn pass ask the usual question | app `a_close_of_a_minimised_window_is_cancelled_and_the_window_comes_forward`, `…_with_an_unconfirmed_stop_still_warns` | 72330b8 |
| 5 | `request_sequence_tests` failed 3 of 9 runs on a loaded PC | The test waits for events, not times: a step's section starts once the fake's log has been quiet for a poll interval and ends when every open stream has its CLOSED note (the fake decrements its open count just before the note — that race was the flake) | `a_normal_start_and_stop_sends_what_it_always_sent`, 30 runs in a row under a parallel workspace build | eb503ed |
| 6 | A Stop during the colour stage was ignored (USB Hybrid + Color sent three more messages); the colour stream could open after `close_stream_all` and be cut without a close | The cancel is checked before each message of that stage and before the colour stream opens; a stream that did open is closed in order by the stop that gives the start up | driver `a_stop_during_the_colour_stage_sends_nothing_more_and_closes_what_opened` | 8d7219a |
| 7 | A start called off at the very beginning left an open preview lit; a start refused early left the cancel flag set for the next one | The open stream is ended first (light off, as `set_start_cancel` promises); every start takes the flag, so an early refusal leaves nothing set | driver `a_start_called_off_at_the_beginning_ends_the_open_preview`, `a_start_refused_early_takes_the_cancel_flag_with_it` | 8d7219a |
| 8 | An owed stop that another program's lock held back returned Ok and cleared the app's warning | It returns an error naming the holder and stays owed; the next stop sends it once the lock is free | driver `an_owed_stop_another_programs_lock_holds_back_is_an_error` | 3868918 |
| 9 | A USB restart could go out without the scanner lock after the driver ended an abandoned stream itself | The lock is taken after the stop (ending the stream had cleared the one taken before) and kept until the reboot command is out | driver `a_usb_restart_after_an_abandoned_stream_takes_the_lock_first` | 0d56761 |
| 10 | After a reconnect that did switch the light off, the warning stayed until a preview ran; the advice "Start ScanCraft again and connect to it" was wrong | The connect tries the stop once more through the report path, before the connected event (it sends nothing when the driver owes nothing); the quit text says what really helps: switch the scanner off, or start and stop a preview | app `a_reconnect_reports_its_own_stop_and_clears_the_warning_it_got_through` | 9e20392 (text), 527cacf (probe) |
| 11 | A failed `close_stream_all` was only in the log; the stop said Ok | The stop returns it as an error ("its streams may still be open"), the close stays owed, the next stop sends it again | driver `a_close_stream_all_that_fails_is_not_reported_as_done` | 6ad11a3 |
| 12 | "A disconnect waits for earlier stops" had no test | New test: a later stop's disconnect on another scanner must not touch it while an earlier stop runs (the device lock would not serialize them) | app `a_disconnect_waits_for_the_stops_asked_before_it` | 7140fdb |
| 13 | The live-check list (section 5) | Rewritten: check 7 uses a lock file naming an ended process instead of a Task-Manager end that proves nothing; logoff (9) before lost Wi-Fi (10), Full-field only; check 10 never with a laser mode unless a hand is on the power button; check 5 also stops at about 3 s and once with colour; check 1 one start and stop per mode and looks for "stop sequence … again"; check 6 notes the administrator prompt and is repeated minimised; added check 10 on the Clean stage | — (document) | 527cacf |

The normal start and stop messages are unchanged: `request_sequence_tests.rs` still compares with the
recorded fixture `tests/fixtures/request_sequences.txt`, which was not recorded again.

## 7. Window-close review (2026-12-24, run 6)

An independent review of the window close (commit 1327a21, run on Windows with a fake scanner; a
second reader confirmed every finding) found four faults. All four are fixed in `217f9b5`, each
with a test that fails without the fix. No scanner and no Windows here: the tests drive the app's
window through a harness that follows eframe 0.36.2 (`wgpu_integration.rs`) — `logic` and then
`ui` in the same pass when the window is visible, only `logic` (no egui pass) when it is
minimised, the window's events cleared after every pass, `CancelClose` honoured, a `Close` command
coming back as a close event of a later pass, and the window manager restoring a window the app
asked to be restored. The old tests set the close request by hand and could not see these faults;
the two minimised-close tests now run through the harness without setting the request a second
time.

| Finding | Fault | Fix | Test (fails without the fix) |
|---|---|---|---|
| scanner-1 (high) | One click on the idle app (no scanner connected) did nothing: `logic` cancelled the close of the visible window too, and `begin_quit` set `shut_down` without asking the window to close. The app stayed open, shut down; the next close dropped unsaved passes without the question; an installer's end request and 'Quit Without Saving' left the window open | `logic` cancels only a hidden window's close; `begin_quit`'s nothing-to-do branch sends `Close` (a second `Close` in a pass that already closes does no harm) | `one_click_closes_the_idle_app`, `a_close_after_a_swallowed_first_click_still_asks`, `quit_without_saving_closes_the_idle_app`, `an_installer_end_request_closes_the_idle_app` |
| scanner-3 (medium) | Closing a minimised window only restored it: the close event is lost between the logic-only pass and the next drawn pass (eframe clears the events; the next input's viewport information replaces the old), so no question and no quit | The request is remembered (`close_asked_hidden`); the next drawn pass asks the window to close again (`send_close`), so the normal flow runs with a real close event — calling the close flow directly would set `shut_down` without closing (the scanner-1 trap) | `a_close_of_a_minimised_window_is_not_lost` (with and without an unsaved pass, 6 s, no second close request); the two older minimised-close tests migrated to the harness |
| scanner-6 (low) | A quit after a failed disconnect (stop unconfirmed, alert showing) closed without the 'Check the Scanner' question: `begin_shutdown` had nothing to do and returned None | `begin_quit`'s None branch, when a stop is unconfirmed, cancels the close and creates the quitting state with an already-finished task; `quitting_window` asks and closes after the answer or its 60 s limit | `a_quit_after_a_failed_disconnect_asks_about_the_scanner` |
| second reader (medium) | A minimised app did not end: an installer's end request or a quit under way are handled only in `ui`, which eframe does not call for a minimised window; a refused request did not bring the window forward | `logic`, while the window is hidden and a session request is pending (`SessionClose::request_pending`) or a quit runs, brings the window forward and asks for a repaint; a quit whose background part is done is finished directly in `logic` (unconfirmed stop: the window comes forward for the warning instead) | `a_minimised_app_ends_for_an_installer` (end request; refused request brings the window forward), `a_minimised_app_finishes_a_quit_under_way` |

Also fixed on the way: `logic` now keeps the stops' closing state current before polling device
events, so a connect it handles (a hidden window) starts no live preview while the app is closing
— without it, four older tests failed under the faithful harness because the auto preview started
inside `poll_device_events` before `ui` had fed the closing state.

**Rule-off check** (the production fixes reverted, harness and tests kept): 12 of the 21 scanner
tests fail — all eight new tests above plus `a_close_of_a_minimised_window_is_cancelled_and_the_window_comes_forward`,
`a_close_of_a_minimised_window_with_an_unconfirmed_stop_still_warns`,
`a_preview_stop_nobody_took_is_said_on_every_stage` and `a_session_end_waits_for_stops_that_still_run`
(the last two because the quit at their end never closed the window). With the fixes: 21 passed,
0 failed.

**Verification** (this machine, Linux, no scanner): `cargo test --release -j 4 -p scancraft --bin
scancraft -- --skip discovery` — 726 passed, 0 failed, 32 ignored; `scancraft-driver` and
`scancraft-driver-revopoint` suites unchanged by this commit (run for the record, see result.md).
The normal start and stop messages are untouched: no driver file changed, and
`request_sequence_tests.rs` still compares with the recorded fixture, which was not recorded again.
Not covered: a real Windows window (the harness models eframe's pass order from its source, not
from a running window); the live checks of section 5 still stand.

## 8. Warnings review (2026-12-24, runs 8-10)

An independent review of the start/stop work (commit 1327a21, run on Windows with a fake scanner; a
second reader confirmed every finding) found eight points about the warnings, the restart and the
live checks, plus one found by the second reader. All are fixed, each with a test that fails
without the fix (rule-off check: the fix reverted, the test rerun — listed per row). No scanner
and no Windows here; the driver tests use the fake scanner, the app tests the simulator and
directly driven device events.

| # | Finding | Fix | Test (fails without the fix) | Commit |
|---|---|---|---|---|
| scanner-2 (high) | Live check 2 told the owner to connect and disconnect beside Revo Scan's running capture; the connect's auto preview would send the start sequence into the other program's stream (a known cause of a hung media server) | The second half of check 2 is deleted; the first half now reads: connect, wait for the live preview, press Stop Preview, wait until the light is off, then Disconnect — the log must show exactly one stop sequence. The fake-scanner test `an_idle_connection_leaves_another_programs_stream_alone` covers the idle case | — (document; the report's section 5 and the row 13 of section 6 corrected) | ddf92d8 |
| scanner-4 (medium) | Reconnecting under another address or link cleared the light warning although no stop was sent: the driver's list of unconfirmed stops was keyed by `ctl.ip` ("usb" for every USB scanner), the app's by serial | The driver's list is keyed by serial number (read with `get_sn` before the device is built, on both links); `confirm_stop` takes the serial, also in the watcher for abandoned streams; every fake scanner in the tests got its own serial (from its address) so parallel tests do not send each other's owed stops | driver `a_reconnect_under_another_address_keeps_the_owed_stop` (reconnect via another name with a foreign lock holder: the stop stays owed, nothing sent) | 12fa3ba |
| scanner-5 (low) | With scanner B connected, scanner A's open stop gave the advice "Disconnect to send the stop again" (which reaches B, not A), was hidden while B captured, and ended the capture-stopped branch early so B's live preview never restarted and "Capture stopped" was replaced by A's warning | `warning()` takes the connected scanner's serial: the "Disconnect" advice goes only to the scanner it would reach, another scanner's entry says "Connect to it … or switch it off"; the capture-stopped branch skips the live preview only when the *connected* scanner's own stop is open (`own_stop_open`), another scanner's open stop keeps the normal text and preview, and the viewport alert carries the reminder while the present scanner streams | app `an_unconfirmed_stop_belongs_to_its_scanner` (extended), `another_scanners_open_stop_does_not_hold_the_connected_one_back` | 222d0dc |
| scanner-7 (low) | The status line kept saying the light may be on after the disconnect's own stop got through (the preview's stop failed after Disconnect was pressed, then the disconnect's stop succeeded) | The full text of the last stop warning put into the status line is remembered (`last_stop_warning`, as said — the capture path appends the points kept); when Disconnected arrives with no open stop, a status that still is exactly that text (or "Disconnecting…") becomes "Disconnected" | app `a_disconnect_whose_own_stop_got_through_replaces_the_stop_warning` | a7b710f |
| scanner-8 (low) | A USB restart whose reboot write was refused was reported as done and cleared an owed stop: over USB a refused write and a broken read after the reboot both arrived as `DriverError::Io`, and the `Ok(Err(_))` arm returned Ok | The USB transport gained a send-only call (`ControlTransport::cgi_send_only`): an error writing the reboot command (or installing the helper script) is an error, a write that was taken counts as sent without waiting for an answer; the Wi-Fi path is unchanged (its client repeats a request up to three times) | driver `a_usb_restart_whose_reboot_write_is_refused_keeps_the_owed_stop` (fake extension unit refusing only the reboot write) | 2b92ae8 |
| scanner-9 (low) | Two driver tests spawned `sleep`, which plain Windows does not have | The foreign lock holder is the test's own process id (a first line `(pid <own id>)` without the second line counts as a living holder); no child process | driver `stop_tests` (both tests pass without `sleep` on the path) | 942ec3e |
| second reader (low) | The light alert could not be ended by following its own advice (switch the scanner off): the entry was removed only by a confirmed stop or a new stream, so the red banner stayed on every stage for the rest of the session; it also came before the progress pill of a running operation and the auto-isolation pill, so those were not shown | The banner has a "Scanner Is Off" action (`ScannerStops::scanners_are_off` removes the entries; a stop that fails again re-adds its own; the driver's owed stop is untouched and still sent at the next connect); the quiet pill of the same state is drawn beside the alert (`viewport_pill_beside_alert`: a running operation's label, what the automatic isolation leaves out) | app `the_light_alert_ends_when_the_user_says_the_scanner_is_off` (clicks the button in a real frame), `the_light_alert_does_not_hide_the_progress_pill` | 97430a9 |

**Rule-off checks** (each fix reverted once, its test rerun, then restored): scanner-4's test fails
with ip-keying; scanner-5's two tests fail with the old `warning(bool)` partitioning and the old
capture-stopped branch; scanner-7's test fails when the Disconnected handler only replaces
"Disconnecting…"; scanner-8's test fails with the old `reboot_now`; the alert tests fail without
the button's click handler and without the pill-beside-alert wiring.

**Verification** (this machine, Linux, no scanner): `scancraft-driver` 69 + 1 passed, 0 failed;
`scancraft-driver-revopoint` 213 passed, 0 failed, 3 ignored; `scancraft` (app) 730 passed,
0 failed, 32 ignored (726 before this review's four new app tests);
`cargo check --target x86_64-pc-windows-gnu -p scancraft-driver-revopoint -p scancraft` passes.
The normal start and stop messages are untouched: `request_sequence_tests.rs` still compares with
the recorded fixture, which was not recorded again. Not covered: a real scanner and a real Windows
window; the live checks of section 5 still stand (check 2 as rewritten in ddf92d8).
