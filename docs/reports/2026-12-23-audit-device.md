# Audit: finding, connecting, starting and stopping the scanner

2026-12-23, commit `46057e8`, reading and offline tests only. No scanner was used and no code was
changed. Line numbers are those of `46057e8`; driver files are in
`crates/scancraft-driver-revopoint/src/`, app files in `apps/scancraft/src/`.

> **Checked by a second reader: see section 5 for the verdicts and the final list** (9 findings: 1 high,
> 6 medium, 2 low; finding 5 dropped, one added). Sections 1-4 are the audit as written.

**9 findings: 2 high, 5 medium, 2 low.** The two high ones end at the same place: the quit gives the
scanner 8 s and then closes without a word, whatever the scanner is doing.

| # | Severity | Finding | Sure | Live check |
|---|---|---|---|---|
| 1 | high | Closing the window during a capture starts a new live preview, and the quit then cuts that start off | driver part proven, app part certain from reading | yes, short |
| 2 | high | Stop with the scanner off the network: lasers-off is first tried after 12.6 s, every result is reported as "Capture stopped" | driver part proven, app part certain from reading | yes, short |
| 3 | medium | An idle connection sends the stop sequence into another program's stream | proven (driver) | no |
| 4 | medium | The lock of a crashed ScanCraft blocks every start for up to 20 min | proven | no |
| 5 | medium | Pause leaves lasers / projector on and only says "Paused" | certain from reading | for the full fix |
| 6 | medium | The driver drops a live stream itself when nobody takes its frames | close proven; that it hangs the scanner is the rule of HANDOFF §3 | no |
| 7 | medium | "The scanner is restarting" when no command reached it | proven (driver) | no |
| 8 | low | Stop during a start is not acted on until the start has finished and the emitters came on | proven (driver) | for the fix |
| 9 | low | Logging off just after a preview stop or Disconnect does not wait for the stop | certain from reading | no |

"Proven" means a test in a scratch copy ran the real driver against a fake scanner on HTTP (§4). The
app crate was not built, as the brief says; its part is the call path given with each finding. The
Windows USB reader (`usb/windows.rs`) was only read.

## 1. Findings

### 1. HIGH: closing the window during a capture starts a live preview, and the quit cuts it off

**Where:** `app.rs:1896` (the guard), `main.rs:557` (clears it), `main.rs:318-320` (never sets it),
`app.rs:3148`, `app.rs:5886-5888`, `app.rs:5903`.

A stopped capture starts the live preview on its own. `auto_start_preview` is meant to skip that while
the window closes, and tests `self.close_window`. That flag is gone by then:

1. A capture runs, the project has unsaved work. The user closes the window, answers "Quit Without
   Saving". `confirm_quit` sets `close_window = true` (`app_tabs.rs:448`).
2. Same frame: `std::mem::take(&mut self.app.close_window)` (`main.rs:557`) sets it back to false and
   turns it into `close_when_idle`, a field of the window, which the app cannot see. `stop_scan` is called.
3. About 1.8 s later `ScanStopped` arrives in `poll_device_events` (`main.rs:517`). Capture becomes
   Idle, `preview_after_stop` (`app.rs:3148`) finds `close_window == false` and starts the preview.
   This happens over USB after every light source, over Wi-Fi after Full-field HD
   (`stream_status.rs:208`).
4. Same frame: `main.rs:560-564` sees Idle, confirms the quit and sends Close. Next frame:
   `begin_shutdown` waits for the device lock, which the preview start holds.
5. `SHUTDOWN_WAIT` is 8 s and has to cover the rest of the start plus the stop. Recorded starts:
   13.4-19.4 s for captures (`2026-12-18-tracking-review.md:207`), 6.1 s to the first frame for the
   quickest USB Full-field start (`captures/2026-12-03-usb-phase3.md`), and a stop takes 1.7-1.9 s.
6. The wait times out. The only trace is a log line, "Scanner shutdown timed out; the device may
   still be streaming" (`app.rs:5887`). The window closes, `main` ends, the runtime is dropped, and
   the media connection goes with it.

This is the killed stream HANDOFF §3 forbids. By the recorded times nearly every such quit is hit: even
the quickest start plus its stop takes 7.9 s. The test shows both outcomes. First
frame after 10 s: the stream is opened and dropped, no stop message at all. First frame after 6 s: the
start gets as far as `0xb04 1` (projector gate on), the stop gets out `0x483`, then the process is
gone; `0xb04 0` and `close_stream_all` are never sent. What is left on is the Full-field projector,
not the laser lines (the capture's own stop ran).

The same 8 s also cuts off:
- closing the window in the first seconds after connecting (the automatic preview, `app.rs:2902`) or
  during any other preview start;
- the logoff path, which has the same limit (`main.rs:214`).

With a saved project the close takes `CloseAction::StopCapture` (`main.rs:318`), which never sets
`close_window`; if the capture then leaves the project dirty, the preview starts behind the Save question.

**Why the existing test passes:** it sets `app.close_window = true` by hand and never runs the main
loop that clears it (`app.rs:13383`).

**Checked:** driver part by test `quit_during_a_preview_start` with the quit code of
`begin_shutdown` copied; app part by reading the path above.

**Smallest fix:** a lasting `closing` flag on the app, set by `confirm_quit` and by the `StopCapture`
branch, cleared when the user cancels, and tested by `auto_start_preview`. For a preview start already
running, the quit must wait for the start and its stop (the start itself is bounded: 20 s for the first
frame), with the "Closing ScanCraft" window showing. Do not abort the start: it has to end in
`shut_down_stream`. *Another job is changing `app.rs` now.*

**Live check:** start a Full-field capture over USB, close the window, Quit Without Saving; then see
in the log whether "live preview: starts on its own" follows and whether the next start works.

### 2. HIGH: Stop with the scanner off the network leaves the lasers on, and the app says "Capture stopped"

**Where:** `control.rs:99-116`, `control.rs:365-374`, `device.rs:994-997`, `app.rs:2769-2770`,
`app.rs:3146`, `app.rs:5886`.

Example: a handheld laser scan over Wi-Fi, the scanner leaves the network's range, the user presses
Stop. Measured with a fake scanner that stops answering:

| Time after Stop | What is tried |
|---|---|
| 0 - 12.6 s | `0x483` (stop the trigger), 4 tries of 3 s |
| **12.6** - 25.2 s | `0xb04 0` (**lasers off**), 4 tries |
| 25.2 - 50.4 s | `0xb01 0`, `0xb03 0` (LEDs) |
| 50.4 - 63.0 s | `close_stream_all` |
| 63.0 s | `stop_scan` returns `Ok(())` |

- **The result is lost.** `turn_off_emitters_and` only logs errors, `stop_scan` always returns `Ok`,
  and the app sends `ScanStopped` without looking at the result. The user reads "Capture stopped · N
  points". If the scanner comes back after 25 s, everything later is delivered except the lasers-off.
  The same happens when the scanner answers but refuses all four messages (second test).
- **Quitting is worse.** After 8 s only `0x483` has been tried. The lasers-off was never sent, and the
  window closes without saying so.
- **Disconnect says "Disconnected" at once** (`app.rs:1846`), before any of this has begun.

Over USB the limits differ (5 s for a HID write, 10 s for a CGI query) but the order, the swallowed
errors and the 8 s are the same; read only. The dead extension unit itself is known (open-issues §4.3);
new here is that the app then reports a successful stop.

**Checked:** tests `stop_on_a_scanner_that_does_not_answer` and
`a_stop_whose_every_emitter_command_fails_is_ok`; app part by reading.

**Smallest fix**, order of the messages unchanged:
1. In the stop sequence one short try per message (about 1 s), then a second round for those that
   failed. All five then get a try inside the quit's 8 s.
2. Let the sequence return whether `0x483` and `0xb04 0` were accepted, and `stop_scan` /
   `stop_preview` / `disconnect` pass that on.
3. The app says: "The scanner did not confirm the stop. The lasers may still be on: reconnect and stop
   a scan, or switch the scanner off." The quit shows the same and waits for a click.

*Another job is changing `app.rs` now.*

**Live check:** start a laser capture over Wi-Fi, switch the PC's Wi-Fi off, press Stop, look at the
scanner and at the message.

### 3. MEDIUM: an idle connection sends the stop sequence into another program's stream

**Where:** `device.rs:712-731` (`stop_sequence`, sent whether or not this device streams),
`device.rs:1082`, `app.rs:1834-1835`, `app.rs:5881-5883`.

`disconnect`, `stop_scan` and `stop_preview` send `0x483`, `0xb04 0`, `0xb01 0`, `0xb03 0`,
`close_stream_all` even when this device has no stream, and do not look at the scanner lock. So:

1. ScanCraft is connected and idle. Another client streams: a check tool, or Revo Scan (which does not
   know our lock file at all).
2. The user presses Disconnect in ScanCraft or closes it.
3. Over Wi-Fi the other client's lasers go off and its stream is closed: a lost scan. Over USB these are
   control queries during a stream, which left the scanner dead until a power cycle before
   (HANDOFF §3). An ordinary quit sends the sequence three times.

The lock is respected everywhere else: in the test the same idle USB connection is refused
`network_settings` because "mode_check" holds the lock, and then sends all five commands on `disconnect`.
Restart Scanner over Wi-Fi has no lock check either (`idle_usb_lock` returns `None` for Wi-Fi).

**Checked:** tests `an_idle_connection_stops_another_clients_stream` and
`an_idle_usb_connection_sends_queries_during_another_clients_stream` (fake USB control link).

**Smallest fix:** a flag on the device, "a stop is owed": set when a start begins, cleared when the
stop sequence was accepted. Without it the three calls send nothing. A flag rather than "is a stream task
open", so that a stop that failed (finding 2) is still repeated by Disconnect.

**Live check:** no.

### 4. MEDIUM: the lock of a crashed ScanCraft blocks every start for up to 20 minutes

**Where:** `scanner_lock.rs:14`, `scanner_lock.rs:35-48`.

The lock file holds the owner's process number, but `try_acquire` never checks whether that process
exists; it only looks at the file's age. After a crash or a kill in Task Manager while streaming:

1. The scanner may still have its lasers or projector on.
2. ScanCraft is started again. Every preview and capture, and over USB already the connect, is refused:
   "the scanner is in use by ScanCraft streaming POP 4 … (pid N)". That is not true.
3. This lasts until the file is 20 min old. The cures the notes give (run a mode once and stop it, or
   Restart Scanner over USB) are blocked by the same lock.

**Checked:** test `a_dead_holders_lock_blocks_the_next_start`.

**Smallest fix:** read the number from the file and take the lock over when that process is gone.
`scancraft_io::lock::process_alive` (`crates/scancraft-io/src/lock.rs:445`) already does the check. A
file without a number (shell scripts) keeps the 20 min rule, and so does a number that Windows has given to
another process meanwhile.

**Live check:** no.

### 5. MEDIUM: Pause leaves the lasers or the projector on, and nothing says so

**Where:** `device.rs:984-987`, `app.rs:3191`, `ui_viewport.rs:546`.

`pause_scan` only sets a flag that makes the media reader throw frames away. The emitters stay as they
are for as long as the pause lasts, with no time limit. The app says "Capture paused" and "Paused". The
VCSEL and the IR LED are not visible, so the user cannot see that they are on.

**Checked:** reading; the flag is read only in `transport.rs`, `color_stream.rs` and `usb/windows.rs`, which skip frames.

**Smallest fix:** say it: "Paused · the scanner's light stays on". Switching it off is a second step:
over Wi-Fi `0xb04 0` / `0xb04 1` goes on and off within a frame (`laser.md:61`). Over USB HANDOFF §3
allows no such message during a stream, so there only the text, although Revo Scan toggles the gate over
HID mid-stream (`captures/2026-12-07-usb-hid-commands.md` §9.4). *Other jobs may be in `ui_*.rs` now.*

**Live check:** only for switching the light off.

### 6. MEDIUM: the driver drops a live stream itself when nobody takes its frames

**Where:** `transport.rs:217-219`, `usb/windows.rs:1004-1006`; triggers `app.rs:2764`, `app.rs:1933`,
`app.rs:2913-2914`.

When the receiver of the frames is gone, the media task returns, which closes the HTTP connection of a
running stream (USB: `Ended::SinkClosed` shuts the source down). No stop message was sent, and the
emitters are on. "Dropping a live stream first is what hangs the media server" (`device.rs:701-703`).
In the test the connection was closed **164 ms** after the receiver was dropped.

The app drops the receiver before the stop is sent: Stop sets `updates = None` at once, the worker ends
at its next frame, and the stop runs in a task that first needs the device lock. Usually `0x483` wins
this race within a few milliseconds and no further frame arrives. It loses when:
- the first `0x483` is not answered, which the driver itself expects ("a running 5-8 MB/s stream can
  starve a control request", `control.rs:99`): the next try is 3.2 s later;
- a live exposure or laser change is just being sent and holds the lock;
- the scan worker ends on an error or a panic (`ScanWorkerEnded` with `Failed`): the stop is only
  sent after the app has seen the event.

**Checked:** test `the_stream_is_closed_without_a_stop_when_the_frames_are_dropped`; the race in the
app by reading. How often it is lost was not measured.

**Smallest fix:** in both readers, when the receiver is gone, keep reading and throw the frames away
until the stop aborts the task. The 30 s give-up still ends a dead stream.

**Live check:** no.

### 7. MEDIUM: "The scanner is restarting (about 40 s)" when no command reached it

**Where:** `control.rs:398-401`, `device.rs:1121-1123`, `scanner_wifi.rs:264-267`.

`reboot_now` ignores the result of `sync` and of `reboot`, and `restart` always returns `Ok`. With a
scanner that answers nothing, the test got `Ok(())` after 78.7 s. The app then disconnects and says "The
scanner is restarting (about 40 s)". A user who presses this because the scanner hangs waits for a
restart that never comes, possibly with the lasers still on.

An error on `reboot` alone proves nothing, because the link goes away with it. `sync` must be answered.

**Checked:** test `a_restart_that_reached_nobody_is_ok`.

**Smallest fix:** `reboot_now` returns an error when `sync` failed; `restart` passes it on. The app
already has the message ("Could not restart the scanner: …").

**Live check:** no.

### 8. LOW: Stop during a start is acted on only after the start has finished

**Where:** `device.rs:472-611` (nothing in `start_stream` can be cancelled), `app.rs:2532`.

Lead 4, but milder than it says: the app does not show idle, it shows "Stopping…" until the end. The
start holds the device lock, runs to its end and switches the emitters on; only then the stop runs. In
the test Stop came at 1.0 s, `0xb04 1` at 7.0 s, `0xb04 0` at 7.1 s. With real start times the user waits
up to about 20 s and sees the lasers come on after pressing Stop.

**Checked:** test `a_stop_during_the_start_does_not_keep_the_emitters_off`.

**Smallest fix:** a cancel flag on the device, looked at after the first frame and before `configure`;
if set, `shut_down_stream` and return. Not earlier: closing a stream before its first frame has never been
tried on purpose. The same flag shortens the quit of finding 1.

**Live check:** yes, for the fix.

### 9. LOW: logging off just after a preview stop or Disconnect does not wait for the stop

**Where:** `main.rs:293-300`, `app.rs:1931`, `app.rs:1830`, `app.rs:3162`, `session_close.rs:251-253`.

On a logoff the app stops the scanner only if `capture` or `streaming` is set. `previewing` is cleared
the moment Live Preview is switched off, the capture is Idle at once after `ScanWorkerEnded`, and
Disconnect removes the connection. In each case the stop still runs in the background (1.7-1.9 s, longer
with a slow scanner). A logoff in that window lets Windows end the process in the middle of it.

**Checked:** reading.

**Smallest fix:** count running stop tasks (`disconnecting` already holds the handles of Disconnect) and
let `session_state` report `streaming` while one runs. *Another job is changing `app.rs` now.*

**Live check:** no.

## 2. The brief's leads

| Lead | Result |
|---|---|
| 1 Stop on a hung scanner | **Confirmed**: 63.0 s, finding 2. No, the lasers are not off after the quit; no, the user is not told |
| 2 `stop_scan` always `Ok` | **Confirmed**, finding 2 |
| 3 Pause | **Confirmed**, finding 5 |
| 4 Stop while starting | **Mostly refuted.** The lock is first come, first served and the start asks for it first, so the stop cannot overtake it in practice; if it did, `stop_early` stops the stream before the start is announced. The app shows "Stopping…", not idle. What remains is finding 8 |
| 5 Who drops a streaming device | Only the end of the runtime at quit, finding 1. A failed start runs `shut_down_stream`; a reconnect is not possible while connected; a panicking worker does not own the device |
| 6 Lock file | Two streaming clients: **refuted** as long as frames flow (`touch` every 60 s, against 20 min) and nobody deletes the file by hand; the lock is let go only after the reader has ended or 6 s have passed. The crashed holder: **confirmed**, finding 4. The lock does not cover a second PC or Revo Scan |
| 7 Connect running at quit | **Refuted as harmful**: a connect opens no stream, and over USB its lock goes with it. If it finishes while the "Closing" window is still up, the automatic preview starts; the `closing` flag of finding 1 covers that |
| 8 Kept values lost after a failed start | True in the driver (test `a_failed_start_loses_the_kept_values`), **no effect in the app**: it sends the same values again with every start (`scan_config`). Not counted |
| 9 Control queries into a USB stream | Wi-Fi settings, restart, parameters, a second connect and discovery are all guarded (own stream, lock, or button disabled). The one hole is the idle stop sequence, finding 3 |

Also looked at and refuted: *a preview stopped while it starts is then shown as running, with an error.*
`PreviewStarted` does not check for it (`app.rs:2909`), but the button is disabled during the start
(`ui_shell.rs:766`), and capture and Disconnect are checked. Only the development script step
`stoppreview` gets there.

## 3. Found sound

- **Failed starts.** Every error in `start_stream` after the stream was opened, and a failed colour
  start, goes through `shut_down_stream`: emitters off, streams closed, then the connection, then the lock.
- **Stop order.** The five messages go out while the media connection is still held, then the readers are
  ended and awaited (6 s for USB), then the lock is released.
- **Start over a running stream** sends the stop sequence first.
- **Preview against capture.** `scan_serial` and the stop generation keep a late preview start or stop
  from touching a newer capture.
- **Setting changes.** Changes still waiting are dropped at Stop (`param_sender.clear`); over USB the
  driver keeps them for the next start.
- **Unplugging and silence.** 30 s without a packet closes the frame channel, and the app ends the
  capture, keeps its points and sends a stop. (A real unplug is still untried, open-issues §4.3.)
- **Closing during a capture** waits for the capture's own stop with no time limit. The fault is what
  happens after it (finding 1).
- **A paused stream** still refreshes the lock and reads the scanner's buttons.

## 4. Tests and output

Baseline in the scratch copy: `cargo test --release -p scancraft-driver-revopoint --lib -- --skip
discovery`: 189 passed, 0 failed, 2 ignored.

The audit tests: a module `audit` appended to `device.rs`, ten tests, one of them run twice; each test
**passes when the fault is there**. All eleven runs passed. The fake scanner answers the control queries
over real HTTP, sends stored Full-field frames every 80 ms, and logs each query with the number of open
media streams. Its times for the first frame (6 and 10 s) are set by the test, chosen from the recorded
starts; the 40 ms per message are the driver's own.

Limits: a fake cannot show whether the real scanner hangs or which light stays on.

### 4.1 Output

**Finding 1, first frame after 10 s, then after 6 s**

```text
--- quit 50 ms after the preview start was asked
       2 ms  streams open 0  close_stream_all
       3 ms  streams open 0  cam_type=mipi&set_display_reso=1&&set_display_width=640&&set_display_height=512&&set_display_type=4
       3 ms  streams open 0  cam_type=mipi&set_depth_output_fmt=3
     605 ms  streams open 0  cam_type=mipi&get_depth_output_fmt
     907 ms  streams open 0  cam_type=mipi&get_depth_output_fmt
    1209 ms  streams open 0  cam_type=mipi&get_depth_output_fmt
    1513 ms  streams open 0  cam_type=mipi&get_depth_output_fmt
    1514 ms  streams open 0  cam_type=mipi&get_display_reso
    1515 ms  streams open 1  MEDIA OPEN
    2117 ms  streams open 1  cam_type=mipi&set_trigger_mode=0
    5517 ms  streams open 0  MEDIA CLOSED BY HOST
    5517 ms  streams open 1  MEDIA OPEN
    8052 ms  streams open 0  MEDIA CLOSED BY HOST
quit timed out: true; streams still open: 0
test device::audit::quit_during_a_preview_start ... ok
test result: ok. 1 passed; 0 failed; finished in 8.39s

--- quit 50 ms after the preview start was asked
       1 ms  streams open 0  close_stream_all
       1 ms  streams open 0  cam_type=mipi&set_display_reso=1&&set_display_width=640&&set_display_height=512&&set_display_type=4
       2 ms  streams open 0  cam_type=mipi&set_depth_output_fmt=3
     604 ms  streams open 0  cam_type=mipi&get_depth_output_fmt
     905 ms  streams open 0  cam_type=mipi&get_depth_output_fmt
    1207 ms  streams open 0  cam_type=mipi&get_depth_output_fmt
    1509 ms  streams open 0  cam_type=mipi&get_depth_output_fmt
    1510 ms  streams open 0  cam_type=mipi&get_display_reso
    1510 ms  streams open 1  MEDIA OPEN
    2113 ms  streams open 1  cam_type=mipi&set_trigger_mode=0
    5514 ms  streams open 0  MEDIA CLOSED BY HOST
    5514 ms  streams open 1  MEDIA OPEN
    7519 ms  streams open 1  system_cmd=echo s 0x3001 6 > /dev/rk_preisp
    7560 ms  streams open 1  system_cmd=echo s 0x488 0 > /dev/rk_preisp
    7601 ms  streams open 1  system_cmd=echo s 0xb11 11000 > /dev/rk_preisp
    7643 ms  streams open 1  system_cmd=echo s 0x911 3000 > /dev/rk_preisp
    7685 ms  streams open 1  system_cmd=echo s 0x903 0x10 > /dev/rk_preisp
    7726 ms  streams open 1  system_cmd=echo s 0xb07 0 > /dev/rk_preisp
    7769 ms  streams open 1  system_cmd=echo s 0x910 7000 > /dev/rk_preisp
    7811 ms  streams open 1  system_cmd=echo s 0x707 250 500 > /dev/rk_preisp
    7853 ms  streams open 1  system_cmd=echo s 0x705 10 > /dev/rk_preisp
    7894 ms  streams open 1  system_cmd=echo s 0xa04 0 > /dev/rk_preisp
    7936 ms  streams open 1  system_cmd=echo s 0xb03 0 > /dev/rk_preisp
    7977 ms  streams open 1  system_cmd=echo s 0xb04 1 > /dev/rk_preisp
    8020 ms  streams open 1  system_cmd=echo s 0x483 > /dev/rk_preisp
    8053 ms  streams open 0  MEDIA CLOSED BY HOST
quit timed out: true; streams still open: 0
test device::audit::quit_during_a_preview_start ... ok
test result: ok. 1 passed; 0 failed; finished in 8.38s
```

**Finding 2**

```text
stop_scan -> Ok(()) after 63.0 s
--- queries of the stop (none answered)
       0 ms  streams open 1  system_cmd=echo s 0x483 > /dev/rk_preisp
    3203 ms  streams open 1  system_cmd=echo s 0x483 > /dev/rk_preisp
    6406 ms  streams open 1  system_cmd=echo s 0x483 > /dev/rk_preisp
    9608 ms  streams open 1  system_cmd=echo s 0x483 > /dev/rk_preisp
   12608 ms  streams open 1  system_cmd=echo s 0xb04 0 > /dev/rk_preisp
   15810 ms  streams open 1  system_cmd=echo s 0xb04 0 > /dev/rk_preisp
   19013 ms  streams open 1  system_cmd=echo s 0xb04 0 > /dev/rk_preisp
   22216 ms  streams open 1  system_cmd=echo s 0xb04 0 > /dev/rk_preisp
   25216 ms  streams open 1  system_cmd=echo s 0xb01 0 > /dev/rk_preisp
   28420 ms  streams open 1  system_cmd=echo s 0xb01 0 > /dev/rk_preisp
   31623 ms  streams open 1  system_cmd=echo s 0xb01 0 > /dev/rk_preisp
   34826 ms  streams open 1  system_cmd=echo s 0xb01 0 > /dev/rk_preisp
   37828 ms  streams open 1  system_cmd=echo s 0xb03 0 > /dev/rk_preisp
   41031 ms  streams open 1  system_cmd=echo s 0xb03 0 > /dev/rk_preisp
   44232 ms  streams open 1  system_cmd=echo s 0xb03 0 > /dev/rk_preisp
   47435 ms  streams open 1  system_cmd=echo s 0xb03 0 > /dev/rk_preisp
   50436 ms  streams open 1  close_stream_all
   53638 ms  streams open 1  close_stream_all
   56841 ms  streams open 1  close_stream_all
   60042 ms  streams open 1  close_stream_all
first try of 0xb04 0 (lasers off): Some(12608) ms after the stop; the quit gives up at 8000 ms
test device::audit::stop_on_a_scanner_that_does_not_answer ... ok
test result: ok. 1 passed; 0 failed; finished in 65.66s

0x483, 0xb04 0, 0xb01 0, 0xb03 0 all refused; stop_scan -> Ok(()), stop_preview -> Ok(())
test device::audit::a_stop_whose_every_emitter_command_fails_is_ok ... ok
test result: ok. 1 passed; 0 failed; finished in 2.98s
```

**Finding 3**

```text
B start_scan -> Custom driver error: the scanner is in use by ScanCraft streaming POP 4 <serial> (pid 5720) (/tmp/audit/an_idle_connection.tmp/scancraft-scanner.lock)
B disconnect -> Ok(())
--- what the scanner got from B while A streams
       1 ms  streams open 1  system_cmd=echo s 0x483 > /dev/rk_preisp
      43 ms  streams open 1  system_cmd=echo s 0xb04 0 > /dev/rk_preisp
      85 ms  streams open 1  system_cmd=echo s 0xb01 0 > /dev/rk_preisp
     127 ms  streams open 1  system_cmd=echo s 0xb03 0 > /dev/rk_preisp
     169 ms  streams open 1  close_stream_all
test device::audit::an_idle_connection_stops_another_clients_stream ... ok
test result: ok. 1 passed; 0 failed; finished in 2.99s

network_settings -> Custom driver error: cannot read the Wi-Fi settings over USB: the scanner is in use by mode_check (pid 5729) (/tmp/audit/an_idle_usb.tmp/scancraft-scanner.lock)
disconnect -> Ok(()); sent [
    "system_cmd=echo%20s%200x483%20%3E%20/dev/rk_preisp",
    "system_cmd=echo%20s%200xb04%200%20%3E%20/dev/rk_preisp",
    "system_cmd=echo%20s%200xb01%200%20%3E%20/dev/rk_preisp",
    "system_cmd=echo%20s%200xb03%200%20%3E%20/dev/rk_preisp",
    "close_stream_all",
]
test device::audit::an_idle_usb_connection_sends_queries_during_another_clients_stream ... ok
test result: ok. 1 passed; 0 failed; finished in 0.17s
```

**Finding 4**

```text
pid 5746 alive: false
start_preview -> Some("Custom driver error: the scanner is in use by ScanCraft streaming POP 4 <serial> (pid 5746) (/tmp/audit/a_dead_holders.tmp/scancraft-scanner.lock)")
USB connect -> Some("Connection failed: not connecting over USB: the scanner is in use by ScanCraft streaming POP 4 <serial> (pid 5746) (/tmp/audit/a_dead_holders.tmp/scancraft-scanner.lock)")
lock file still there: true
test device::audit::a_dead_holders_lock_blocks_the_next_start ... ok
test result: ok. 1 passed; 0 failed; finished in 0.02s
```

**Finding 6**

```text
--- frames receiver dropped at 0, stop asked at 1500
     164 ms  streams open 0  MEDIA CLOSED BY HOST
test device::audit::the_stream_is_closed_without_a_stop_when_the_frames_are_dropped ... ok
test result: ok. 1 passed; 0 failed; finished in 4.59s
```

**Finding 7**

```text
restart -> Ok(()) after 78.7 s, no query answered
test device::audit::a_restart_that_reached_nobody_is_ok ... ok
test result: ok. 1 passed; 0 failed; finished in 78.67s
```

**Finding 8**

```text
Stop pressed at 1000 ms
--- start asked at 0
       0 ms  streams open 0  cam_type=imu&get_IMUStatus
       1 ms  streams open 0  close_stream_all
       1 ms  streams open 0  cam_type=mipi&set_display_reso=1&&set_display_width=640&&set_display_height=512&&set_display_type=4
       2 ms  streams open 0  cam_type=mipi&set_depth_output_fmt=3
     603 ms  streams open 0  cam_type=mipi&get_depth_output_fmt
     904 ms  streams open 0  cam_type=mipi&get_depth_output_fmt
    1206 ms  streams open 0  cam_type=mipi&get_depth_output_fmt
    1509 ms  streams open 0  cam_type=mipi&get_depth_output_fmt
    1509 ms  streams open 0  cam_type=mipi&get_display_reso
    1510 ms  streams open 1  MEDIA OPEN
    2113 ms  streams open 1  cam_type=mipi&set_trigger_mode=0
    5512 ms  streams open 0  MEDIA CLOSED BY HOST
    5512 ms  streams open 1  MEDIA OPEN
    6520 ms  streams open 1  system_cmd=echo s 0x3001 6 > /dev/rk_preisp
    6561 ms  streams open 1  system_cmd=echo s 0x488 0 > /dev/rk_preisp
    6603 ms  streams open 1  system_cmd=echo s 0xb11 11000 > /dev/rk_preisp
    6645 ms  streams open 1  system_cmd=echo s 0x911 3000 > /dev/rk_preisp
    6686 ms  streams open 1  system_cmd=echo s 0x903 0x10 > /dev/rk_preisp
    6728 ms  streams open 1  system_cmd=echo s 0xb07 0 > /dev/rk_preisp
    6769 ms  streams open 1  system_cmd=echo s 0x910 7000 > /dev/rk_preisp
    6811 ms  streams open 1  system_cmd=echo s 0x707 250 500 > /dev/rk_preisp
    6852 ms  streams open 1  system_cmd=echo s 0x705 10 > /dev/rk_preisp
    6894 ms  streams open 1  system_cmd=echo s 0xa04 0 > /dev/rk_preisp
    6935 ms  streams open 1  system_cmd=echo s 0xb03 0 > /dev/rk_preisp
    6977 ms  streams open 1  system_cmd=echo s 0xb04 1 > /dev/rk_preisp
    7019 ms  streams open 1  system_cmd=echo s 0x483 > /dev/rk_preisp
    7060 ms  streams open 1  system_cmd=echo s 0xb04 0 > /dev/rk_preisp
    7101 ms  streams open 1  system_cmd=echo s 0xb01 0 > /dev/rk_preisp
    7143 ms  streams open 1  system_cmd=echo s 0xb03 0 > /dev/rk_preisp
    7184 ms  streams open 1  close_stream_all
    7185 ms  streams open 0  MEDIA CLOSED BY HOST
    7185 ms  streams open 0  system_cmd=echo s 0x483 > /dev/rk_preisp
    7227 ms  streams open 0  system_cmd=echo s 0xb04 0 > /dev/rk_preisp
    7268 ms  streams open 0  system_cmd=echo s 0xb01 0 > /dev/rk_preisp
    7310 ms  streams open 0  system_cmd=echo s 0xb03 0 > /dev/rk_preisp
    7352 ms  streams open 0  close_stream_all
test device::audit::a_stop_during_the_start_does_not_keep_the_emitters_off ... ok
test result: ok. 1 passed; 0 failed; finished in 7.36s
```

**Lead 8**

```text
start -> Parameter unsupported or invalid: colour needs the RGB calibration, which could not be read from the scanner; kept now: HeldCamera { exposure_us: None, gain: None }
test device::audit::a_failed_start_loses_the_kept_values ... ok
test result: ok. 1 passed; 0 failed; finished in 0.02s
```

### 4.2 The test module

Append to `device.rs`. `audit_camparam.yaml` is the text of the constant `YAML` of the existing test
module (`device.rs:1214`). The lock file is in the temp folder: run each test in its own process with its own
`TMPDIR`, or all with `--test-threads=1` (about 3 min).

```sh
cargo test --release -p scancraft-driver-revopoint --lib -- audit:: --nocapture --test-threads=1
FIRST_FRAME_S=10 cargo test --release -p scancraft-driver-revopoint --lib -- audit::quit --nocapture
```

```rust
#[cfg(test)]
mod audit {
    //! Scratch proofs (never committed).
    use super::*;
    use std::sync::atomic::AtomicUsize;
    use std::sync::Mutex as StdMutex;
    use std::time::Instant;
    use tokio::io::AsyncWriteExt;
    use tokio::net::TcpListener;

    const YAML: &str = include_str!("audit_camparam.yaml");
    static ONE: StdMutex<()> = StdMutex::new(());

    /// (ms since the fake started, what, media streams open)
    type Log = Arc<StdMutex<Vec<(u128, String, usize)>>>;

    struct Fake {
        addr: String,
        open: Arc<AtomicUsize>,
        log: Log,
        /// 0 = answers, 1 = accepts and never answers, 2 = every rk_preisp write fails
        mode: Arc<AtomicUsize>,
        t0: Instant,
        _rt: tokio::runtime::Runtime,
    }

    /// The fake scanner on a runtime of its own (it outlives the app's runtime).
    fn fake(first_frame: Duration) -> Fake {
        let rt = tokio::runtime::Builder::new_multi_thread().worker_threads(2).enable_all().build().unwrap();
        let t0 = Instant::now();
        let (open, log, mode) = (Arc::new(AtomicUsize::new(0)), Log::default(), Arc::new(AtomicUsize::new(0)));
        let listener = rt.block_on(TcpListener::bind("127.0.0.1:0")).unwrap();
        let addr = listener.local_addr().unwrap().to_string();
        let (o, l, m) = (open.clone(), log.clone(), mode.clone());
        let first_media: Arc<StdMutex<Option<Instant>>> = Arc::default();
        rt.spawn(async move {
            while let Ok((mut sock, _)) = listener.accept().await {
                let (o, l, m) = (o.clone(), l.clone(), m.clone());
                let first_media = first_media.clone();
                tokio::spawn(async move {
                    let mut head = Vec::new();
                    let mut buf = [0u8; 4096];
                    while !head.windows(4).any(|w| w == b"\r\n\r\n") {
                        match sock.read(&mut buf).await {
                            Ok(0) | Err(_) => return,
                            Ok(n) => head.extend_from_slice(&buf[..n]),
                        }
                    }
                    let path = String::from_utf8_lossy(&head).split_whitespace().nth(1).unwrap_or("").to_string();
                    let note = |what: &str, n: usize| l.lock().unwrap().push((t0.elapsed().as_millis(), what.to_string(), n));
                    if path.contains("zx_media.cgi") {
                        note("MEDIA OPEN", o.fetch_add(1, Ordering::SeqCst) + 1);
                        let _ = sock.write_all(b"HTTP/1.1 200 OK\r\nConnection: close\r\n\r\n").await;
                        // A third of the depth plane set (a full or empty one is no depth frame), IR 30.
                        let mut raw = vec![30u8; 640 * 512 * 4];
                        raw[..640 * 512 * 2].fill(0);
                        for px in raw[..640 * 512 * 2 / 3].chunks_exact_mut(2) {
                            px.copy_from_slice(&25_000u16.to_le_bytes());
                        }
                        raw[..4].copy_from_slice(b"abcd");
                        // A stored QuickLZ block (as `full_field_packet` above).
                        let mut packet = vec![0x02];
                        packet.extend_from_slice(&((9 + raw.len()) as u32).to_le_bytes());
                        packet.extend_from_slice(&(raw.len() as u32).to_le_bytes());
                        packet.extend_from_slice(&raw);
                        let wire = crate::media::wire_record(&packet);
                        // The scanner's first frame comes `first_frame` after the first media
                        // request; a closed connection is noticed before it.
                        let due = *first_media.lock().unwrap().get_or_insert_with(Instant::now) + first_frame;
                        let closed = tokio::time::timeout_at(due.into(), sock.read(&mut buf)).await.is_ok();
                        while !closed {
                            if sock.write_all(&wire).await.is_err() {
                                break;
                            }
                            // ~12 frames a second, as Full-field HD over USB / Wi-Fi colour.
                            if tokio::time::timeout(Duration::from_millis(80), sock.read(&mut buf)).await.is_ok() {
                                break;
                            }
                        }
                        note("MEDIA CLOSED BY HOST", o.fetch_sub(1, Ordering::SeqCst) - 1);
                        return;
                    }
                    let q = path.split_once('?').map_or("", |x| x.1).replace("%20", " ").replace("%3E", ">");
                    note(&q, o.load(Ordering::SeqCst));
                    let mode = m.load(Ordering::SeqCst);
                    if mode == 1 {
                        tokio::time::sleep(Duration::from_secs(300)).await;
                        return;
                    }
                    let (status, body) = if path.contains("camparam.yaml") {
                        ("200 OK", YAML.to_string())
                    } else if path.contains("download=") {
                        ("404 Not Found", String::new())
                    } else if mode == 2 && path.contains("rk_preisp") {
                        ("200 OK", r#"{"result":-1}"#.to_string())
                    } else {
                        ("200 OK", r#"{"result":0,"return":0}"#.to_string())
                    };
                    let _ = sock.write_all(format!("HTTP/1.1 {status}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}", body.len()).as_bytes()).await;
                });
            }
        });
        Fake { addr, open, log, mode, t0, _rt: rt }
    }

    impl Fake {
        fn ms(&self) -> u128 {
            self.t0.elapsed().as_millis()
        }
        fn print(&self, title: &str, from: u128) {
            println!("--- {title}");
            for (t, q, n) in self.log.lock().unwrap().iter().filter(|e| e.0 >= from) {
                println!("  {:>6} ms  streams open {n}  {q}", t - from);
            }
        }
        fn got(&self, from: u128, needle: &str) -> bool {
            self.log.lock().unwrap().iter().any(|e| e.0 >= from && e.1.contains(needle))
        }
    }

    fn app_rt() -> tokio::runtime::Runtime {
        tokio::runtime::Builder::new_multi_thread().worker_threads(2).enable_all().build().unwrap()
    }
    fn device(rt: &tokio::runtime::Runtime, f: &Fake) -> RevopointDevice {
        rt.block_on(RevopointDevice::new_wifi(&f.addr, "D00000000B0S00E1B".into())).expect("connects")
    }

    /// F1: the app's quit (`begin_shutdown`, app.rs 5872-5889, copied) while the automatic
    /// preview after a capture is still starting.
    #[test]
    fn quit_during_a_preview_start() {
        let _one = ONE.lock().unwrap_or_else(|e| e.into_inner());
        let secs = std::env::var("FIRST_FRAME_S").ok().and_then(|s| s.parse().ok()).unwrap_or(6);
        let f = fake(Duration::from_secs(secs));
        let rt = app_rt();
        let dev = Arc::new(tokio::sync::Mutex::new(device(&rt, &f)));
        std::thread::sleep(Duration::from_millis(20));
        let start = f.ms();
        let d = dev.clone();
        rt.spawn(async move {
            let mut dev = d.lock().await;
            let _rx = dev.start_preview().await;
        });
        std::thread::sleep(Duration::from_millis(50));
        let quit = rt.spawn(async move {
            let stop = async move {
                let mut dev = dev.lock().await;
                let _ = dev.stop_scan().await;
                let _ = dev.stop_preview().await;
                let _ = dev.disconnect().await;
            };
            tokio::time::timeout(Duration::from_secs(8), stop).await.is_err()
        });
        let timed_out = rt.block_on(quit).unwrap();
        drop(rt); // the end of main
        std::thread::sleep(Duration::from_millis(300));
        f.print("quit 50 ms after the preview start was asked", start);
        println!("quit timed out: {timed_out}; streams still open: {}", f.open.load(Ordering::SeqCst));
        assert!(timed_out && f.got(start, "MEDIA CLOSED BY HOST"));
        assert!(!f.got(start, "0xb04 0"), "the emitters were switched off");
    }

    /// F2: Stop while the scanner does not answer.
    #[test]
    fn stop_on_a_scanner_that_does_not_answer() {
        let _one = ONE.lock().unwrap_or_else(|e| e.into_inner());
        let f = fake(Duration::from_millis(10));
        let rt = app_rt();
        let mut dev = device(&rt, &f);
        let _rx = rt.block_on(dev.start_scan(&ScanConfig::default())).unwrap();
        assert!(f.got(0, "0xb04 1"));
        f.mode.store(1, Ordering::SeqCst);
        let from = f.ms();
        let t = Instant::now();
        let r = rt.block_on(dev.stop_scan());
        println!("stop_scan -> {r:?} after {:.1} s", t.elapsed().as_secs_f32());
        f.print("queries of the stop (none answered)", from);
        let first_off = f.log.lock().unwrap().iter().find(|e| e.0 >= from && e.1.contains("0xb04 0")).map(|e| e.0 - from);
        println!("first try of 0xb04 0 (lasers off): {first_off:?} ms after the stop; the quit gives up at 8000 ms");
        assert!(r.is_ok() && first_off.unwrap() > 8000);
    }

    /// F2b: every emitter command refused: the stop still says Ok.
    #[test]
    fn a_stop_whose_every_emitter_command_fails_is_ok() {
        let _one = ONE.lock().unwrap_or_else(|e| e.into_inner());
        let f = fake(Duration::from_millis(10));
        let rt = app_rt();
        let mut dev = device(&rt, &f);
        let _rx = rt.block_on(dev.start_scan(&ScanConfig::default())).unwrap();
        f.mode.store(2, Ordering::SeqCst);
        let r = rt.block_on(dev.stop_scan());
        println!("0x483, 0xb04 0, 0xb01 0, 0xb03 0 all refused; stop_scan -> {r:?}, stop_preview -> {:?}", rt.block_on(dev.stop_preview()));
        assert!(r.is_ok());
    }

    /// F3: an idle second connection ends the first client's stream.
    #[test]
    fn an_idle_connection_stops_another_clients_stream() {
        let _one = ONE.lock().unwrap_or_else(|e| e.into_inner());
        let f = fake(Duration::from_millis(10));
        let rt = app_rt();
        let mut a = device(&rt, &f);
        let _rx = rt.block_on(a.start_scan(&ScanConfig::default())).unwrap();
        let mut b = device(&rt, &f);
        std::thread::sleep(Duration::from_millis(20));
        let from = f.ms();
        println!("B start_scan -> {}", rt.block_on(b.start_scan(&ScanConfig::default())).err().map(|e| e.to_string().replace("D00000000B0S00E1B", "<serial>")).unwrap());
        assert!(!f.got(from, ""), "the refused start sent nothing");
        println!("B disconnect -> {:?}", rt.block_on(b.disconnect()));
        f.print("what the scanner got from B while A streams", from);
        assert!(f.got(from, "0xb04 0") && f.got(from, "close_stream_all"));
        rt.block_on(a.stop_scan()).unwrap();
    }

    /// F3b: the same over a link that takes no control query during a stream (USB).
    #[test]
    fn an_idle_usb_connection_sends_queries_during_another_clients_stream() {
        let _one = ONE.lock().unwrap_or_else(|e| e.into_inner());
        struct Usb(Arc<StdMutex<Vec<String>>>);
        #[async_trait]
        impl crate::control::ControlTransport for Usb {
            async fn cgi_once(&self, q: &str) -> Result<Option<String>, DriverError> {
                self.0.lock().unwrap().push(q.into());
                Ok(Some(r#"{"result":0,"return":0}"#.into()))
            }
            async fn download(&self, _: &str) -> Result<Vec<u8>, DriverError> {
                Err(DriverError::Timeout)
            }
            fn safe_during_stream(&self) -> bool {
                false
            }
        }
        let f = fake(Duration::from_millis(10));
        let rt = app_rt();
        let mut b = device(&rt, &f);
        let sent = Arc::new(StdMutex::new(Vec::new()));
        b.ctl = Control::with_transport(Usb(sent.clone()), "usb");
        b.info.active_transport = DeviceTransport::Usb { vid: 0x2207, pid: 0x110c, serial: None, control_interface: 0, stream_endpoint: 0 };
        let _other = crate::scanner_lock::ScannerLock::try_acquire("mode_check").unwrap();
        println!("network_settings -> {}", rt.block_on(b.network_settings()).err().unwrap());
        assert!(sent.lock().unwrap().is_empty());
        println!("disconnect -> {:?}; sent {:#?}", rt.block_on(b.disconnect()), sent.lock().unwrap());
        assert_eq!(sent.lock().unwrap().len(), 5);
    }

    /// F4: the lock of a process that is gone.
    #[test]
    fn a_dead_holders_lock_blocks_the_next_start() {
        let _one = ONE.lock().unwrap_or_else(|e| e.into_inner());
        let path = crate::scanner_lock::lock_path();
        let mut child = std::process::Command::new("true").spawn().unwrap();
        let pid = child.id();
        child.wait().unwrap();
        std::fs::write(&path, format!("ScanCraft streaming POP 4 <serial> (pid {pid})\n")).unwrap();
        println!("pid {pid} alive: {}", std::path::Path::new(&format!("/proc/{pid}")).exists());
        let f = fake(Duration::from_millis(10));
        let rt = app_rt();
        let mut dev = device(&rt, &f);
        let start = rt.block_on(dev.start_preview()).err().map(|e| e.to_string());
        let usb = connect_lock().err().map(|e| e.to_string());
        let left = path.exists();
        std::fs::remove_file(&path).unwrap();
        println!("start_preview -> {start:?}\nUSB connect -> {usb:?}\nlock file still there: {left}");
        assert!(start.is_some() && usb.is_some() && left);
    }

    /// F5: the consumer of the frames goes away before the stop: the driver closes the live stream.
    #[test]
    fn the_stream_is_closed_without_a_stop_when_the_frames_are_dropped() {
        let _one = ONE.lock().unwrap_or_else(|e| e.into_inner());
        let f = fake(Duration::from_millis(10));
        let rt = app_rt();
        let mut dev = device(&rt, &f);
        let mut rx = rt.block_on(dev.start_scan(&ScanConfig { color_texture: false, ..Default::default() })).unwrap();
        assert!(rt.block_on(rx.recv()).is_some(), "frames arrive");
        std::thread::sleep(Duration::from_millis(300));
        let from = f.ms();
        drop(rx);
        std::thread::sleep(Duration::from_millis(1500));
        f.print("frames receiver dropped at 0, stop asked at 1500", from);
        assert!(f.got(from, "MEDIA CLOSED BY HOST") && !f.got(from, "0x483"));
        rt.block_on(dev.stop_scan()).unwrap();
    }

    /// F6: Stop while starting: the start goes on and switches the emitters on.
    #[test]
    fn a_stop_during_the_start_does_not_keep_the_emitters_off() {
        let _one = ONE.lock().unwrap_or_else(|e| e.into_inner());
        let f = fake(Duration::from_secs(5));
        let rt = app_rt();
        let dev = Arc::new(tokio::sync::Mutex::new(device(&rt, &f)));
        let d = dev.clone();
        let start = f.ms();
        let task = rt.spawn(async move {
            let mut dev = d.lock().await;
            let _rx = dev.start_scan(&ScanConfig::default()).await.unwrap();
            let _ = dev.stop_scan().await; // stop_early, app.rs 2532-2534
        });
        std::thread::sleep(Duration::from_secs(1));
        println!("Stop pressed at {} ms", f.ms() - start);
        rt.block_on(async { let _ = dev.lock().await.stop_scan().await; });
        rt.block_on(task).unwrap();
        f.print("start asked at 0", start);
    }

    /// F7: Restart on a scanner that does not answer.
    #[test]
    fn a_restart_that_reached_nobody_is_ok() {
        let _one = ONE.lock().unwrap_or_else(|e| e.into_inner());
        let f = fake(Duration::from_millis(10));
        let rt = app_rt();
        let mut dev = device(&rt, &f);
        f.mode.store(1, Ordering::SeqCst);
        let t = Instant::now();
        let r = rt.block_on(dev.restart());
        println!("restart -> {r:?} after {:.1} s, no query answered", t.elapsed().as_secs_f32());
        assert!(r.is_ok());
    }

    /// Lead 8.
    #[test]
    fn a_failed_start_loses_the_kept_values() {
        let _one = ONE.lock().unwrap_or_else(|e| e.into_inner());
        let f = fake(Duration::from_millis(10));
        let rt = app_rt();
        let mut dev = device(&rt, &f);
        dev.held_camera = HeldCamera { exposure_us: Some(8000), gain: Some(4) };
        let e = rt.block_on(dev.start_scan(&ScanConfig { color_texture: true, ..Default::default() })).err().unwrap();
        println!("start -> {e}; kept now: {:?}", dev.held_camera);
        assert!(dev.held_camera.is_empty());
    }
}
```

## 5. Check

2026-12-23, by a reader who did not write the audit. Every quoted line was opened and each path followed
from the user's action; no scanner, no Windows, app crate not built. **Run:** the audit's ten tests (one
twice), each in its own process and temp folder: all eleven show the fault with the audit's numbers. Three
new tests (5.4). **Only read:** the whole app side, `usb/windows.rs`, `session_close.rs`.

### 5.1 Verdicts

| # | Verdict | Reason |
|---|---|---|
| 1 | **holds with corrections**, high | `close_prompt` sets the flag and `main.rs:557` takes it in the same frame; `ScanStopped` comes later, so the guard at `app.rs:1896` can never see it. Nothing repairs it, only a log line tells. Corrections: (a) the commoner way in needs no capture at the close: every Stop starts a preview, so stop, save, close within some 10 s is cut off too, and the `closing` flag alone does not cover it; (b) the start times are USB times, no Wi-Fi start was found on record; (c) the wait has a second limit, `quitting_window` closes after `SHUTDOWN_WAIT + REMOVE_WAIT` = 38 s (`main.rs:351`), and the logoff uses the same constant and cannot be made longer |
| 2 | **holds with corrections**, high -> **medium** | True, but it needs a scanner that stops answering during a scan: rare but realistic, and no code can switch the lasers off then; what is wrong is the message. Corrections: (a) the 63 s are for a scanner that is silent; when the PC's own Wi-Fi is off, requests fail at once and the stop returned `Ok` after **3.0 s** in a test, so the live check given shows the false message but not the 63 s (carry the scanner out of range for that); (b) after 30 s of silence without a Stop the user is told ("the scanner stopped sending frames"); (c) after a Wi-Fi Full-field capture the automatic preview then fails and says so, after a laser capture nothing does; (d) over USB "accepted" only means that the HID write was taken (`usb/control.rs`, `preisp_direct`) |
| 3 | **holds with corrections**, medium | No guard on the way (`stop_reported` tests `streaming` only for its messages). Correction: it also happens after an own stream: Disconnect and quit send the sequence two or three times, and the lock is let go after the first |
| 4 | **holds with corrections**, medium | The file's age is the only test. Corrections: the error does name the lock file, so an expert can delete it; `scancraft-io` is only a **dev**-dependency of the driver, the fix has to make it a normal one (no cycle); the file also survives a logoff or restart that ended the process |
| 5 | **refuted** as a defect | Intended and written down: "Pause / Resume: host-side flag only, nothing sent" (`captures/2026-12-04-usb-modes.md:186`), "the device may keep streaming" (`guides/adding-a-scanner.md:491`). The running stream is also needed: the scanner's Play button is read from it while paused (`frame-header.md:176`). "Paused" says nothing false. "The scanner's light stays on" is a fair wish for the text, not a finding |
| 6 | **holds with corrections**, medium, **likely** | The driver does close it (rerun: 164-240 ms). Corrections: (a) `0x483` does not end the race: in Revo's log laser frames keep coming after it (484 in about 55 s, `captures/2026-12-07-usb-hid-commands.md` §9.4), and with frames still coming an ordinary Stop closed the connection after `0xb03 0`, *before* `close_stream_all` (test). So "Stop order" in section 3 is not true for the app's Stop; (b) that is evidence against the harm as well: the 20 recorded stops went well, so only a close before `0x483` is a plausible hang; (c) the fix as written reads a live stream for ever when no stop follows, and goes on recording: it needs a limit and must stop the recorder |
| 7 | **holds with corrections**, medium | Correction to the fix: a scanner that answers "busy" (503) gives `Ok(None)`, not an error, and `reboot_now` drops that too (test: both refused, the restart still counts as sent). "Error when `sync` failed" would miss it |
| 8 | **holds**, low | The app says "Stopping..." meanwhile, and the order is deliberate (comment in `stop_scan`). What remains is the wait and the light coming on after Stop |
| 9 | **holds**, low | `previewing` is cleared and the connection taken before the stop runs; `track_scanner_stop` then also removes the session-end stop |

### 5.2 Added

**10. MEDIUM, likely: the PC goes to sleep during a capture or live preview, and the stream is cut without a
stop.** The app never asks Windows to stay awake and does not handle the sleep message: no
`SetThreadExecutionState`, power request or `WM_POWERBROADCAST` in the repository, nor in the sources of
winit 0.30.13 and eframe 0.36.2; `session_close.rs:562-576` handles session end and close only. The
preview starts on its own after connecting and after most captures (`app.rs:1896`) and has no time limit.
So a turntable pass without touching the PC, or a laptop left with the preview on, ends in Windows' idle
sleep: the capture is cut short, the host is gone from a running stream (HANDOFF §3), and the lasers or
projector can stay on until someone wakes the PC. Only read; not tried whether a running USB camera keeps
Windows awake by itself, nor what the scanner does.

Also read, nothing found that holds: discovery, Wi-Fi and USB connect, parameter sender, laser
auto-exposure, scanner buttons, colour stream, preview / capture hand-over, a start that fails after Stop.

### 5.3 Final list, by damage

**9 findings: 1 high, 6 medium, 2 low.** Driver files in `crates/scancraft-driver-revopoint/src/`, app
files in `apps/scancraft/src/`.

1. **high** (old 1), `main.rs:557`, `app.rs:1896`, `app.rs:5886`: closing the window during or shortly after a
   capture meets a starting live preview; the quit gives up after 8 s and drops the stream, projector
   possibly on. *Sure* (driver by test, app by reading; that the scanner hangs is the HANDOFF rule).
   Fix: a lasting `closing` flag tested by `auto_start_preview`; and while a preview start is running let
   the window's quit wait for it and its stop, with a limit of its own (about 40 s, also in
   `quitting_window`). The logoff keeps 8 s.
2. **medium** (old 2), `control.rs:365`, `device.rs:994`, `app.rs:2769`: a stop that reached nobody is reported
   as "Capture stopped"; lasers may be on; a quit gives up before lasers-off was tried. *Sure.* Fix: return
   whether `0x483` and `0xb04 0` got through and say so; one short try per message, then a second round,
   `close_stream_all` last.
3. **medium** (new 10), `session_close.rs:562`, `app.rs:1896`: PC sleep cuts a running stream, light may stay on.
   *Likely.* Fix: `SetThreadExecutionState(ES_CONTINUOUS | ES_SYSTEM_REQUIRED)` while a capture or preview
   runs, cleared after. A closed lid would need the suspend message; that is a second step.
4. **medium** (old 4), `scanner_lock.rs:35`: after a crash every start is refused for up to 20 min, also the runs
   that would switch the light off. *Sure.* Fix: take the lock over when its process is gone
   (`scancraft_io::lock::process_alive`, new normal dependency); else the 20 min rule.
5. **medium** (old 3), `device.rs:712`, `device.rs:1082`: Disconnect or quit of an idle connection ends another
   program's stream; over USB these are the forbidden queries. *Sure.* Fix: flag "a stop is owed", set when
   a start begins, cleared after a stop that got through; without it send nothing.
6. **medium** (old 6), `transport.rs:217`, `usb/windows.rs:1004`: the driver closes a live stream itself when its
   frames are no longer taken, before the stop was sent. *Likely* (close by test, hang not seen). Fix: go
   on reading and discard, without recording, until the stop comes, at most 30 s.
7. **medium** (old 7), `control.rs:398`, `device.rs:1121`: "The scanner is restarting" although nothing reached
   it. *Sure.* Fix: send `sync` through `cgi` (it retries "busy") and return its error; treat "busy" on
   `reboot` as an error, a lost connection not.
8. **low** (old 8), `device.rs:472`, `app.rs:2532`: Stop during a start waits for the whole start, and the
   emitters come on after it. *Sure.* Fix: a cancel flag looked at after the first frame, before
   `configure`, ending in `shut_down_stream`. It also shortens the wait of 1.
9. **low** (old 9), `main.rs:293`, `app.rs:1830`, `app.rs:1931`: a logoff right after a preview stop or
   Disconnect does not wait for the stop. *Sure* (read). Fix: count running stop tasks as `streaming`, and
   keep the session-end stop until they have ended.

Dropped: old 5 (Pause leaves the light on): intended and documented.

### 5.4 The three new tests

Added to the module of 4.2, which the first two use unchanged. For the third the fake answers `503` to
every `system_cmd` query (`mode` 3).

```text
control address changed to a closed port after the start, then stop_scan:
stop_scan -> Ok(()) after 3.0 s

frames receiver dropped and stop_scan called at once, the fake goes on sending every 80 ms:
       1 ms  streams open 1  system_cmd=echo s 0x483 > /dev/rk_preisp
      43 ms  streams open 1  system_cmd=echo s 0xb04 0 > /dev/rk_preisp
      85 ms  streams open 1  system_cmd=echo s 0xb01 0 > /dev/rk_preisp
     127 ms  streams open 1  system_cmd=echo s 0xb03 0 > /dev/rk_preisp
     165 ms  streams open 0  MEDIA CLOSED BY HOST
     169 ms  streams open 0  close_stream_all

cgi_once("sync"), then reboot_now(), on a scanner that answers busy:
sync -> Ok(None)
       1 ms  system_cmd=sync
       1 ms  system_cmd=sync
       2 ms  system_cmd=reboot          (reboot_now returns nothing, restart returns Ok)
```
