# Review of the USB session's work on dev (eba263e..3636f24), 2026-12-06

For the USB/laptop session (driver and Connect stage are its area). Nothing here is fixed yet.

Scope: the 24 commits between the dev build of 2026-12-05 (`eba263e`) and `3636f24`: Scanner Wi-Fi
settings, USB laser modes and Single Line, the marker pose guard and Single Line + Marker, exact
Kabsch, docs incl. `docs/STATUS.md`. Four reviewers (Wi-Fi, USB/laser, tracking, docs + public-repo
scan), each finding checked by a skeptic that tried to refute it in the code at `3636f24`.
Result: **0 high, 3 medium, 8 low** confirmed; 7 refuted. The public-repo scan found no serial
numbers, network names, passwords, MAC addresses or private paths in the diff.

## Medium

1. **Scanner Wi-Fi Apply cannot work over Wi-Fi** (`wifi.rs` `piece_commands` ~l.248,
   `control.rs` `HttpControl::cgi_once` ~l.53). Every piece is `printf '<body>' > <file>`. Over HTTP
   the query goes through `reqwest` / `url` 2.5.8, which percent-encodes `'` as `%27` in http query
   strings (`SPECIAL_QUERY`), and this firmware's CGI does not decode `%27`
   (`device-internals.md` §1; the raw-`'` rule was found with curl, which does not re-encode). The
   scanner's shell gets `printf %27…%27`, the staged copy never matches, and after 12 read-backs
   Apply fails safely with "the scanner's copy differs; nothing changed". The live runs
   (`wifi_settings selftest`, the 2026-12-06 switch) were over USB, where `'` passes untouched.
   Fix: build pieces without characters `url` re-encodes (`'`, `"`, `#`, `<`, `>`), e.g. unquoted
   with every non-alphanumeric byte as `\\ooo`; add a test that the final reqwest URL holds no
   `%27`, and one Wi-Fi run of the selftest. `wifi-modes.md` §3 and the module comment claim both
   links work.
2. **Wi-Fi passwords can reach the log file and the form** (`control.rs` l.61, 64, 70;
   `wifi.rs` ~l.255 and ~l.328; `scanner_wifi.rs` l.193). Letters and digits of SSID and
   passphrase go raw into the `printf` query. A failed HTTP send logs
   `warn!("{query}: {e} (retry …)")` (warn reaches `logs/*.log`), reqwest's error repeats the full
   URL, and after the last retry `ConnectionFailed("{query}: {e}")` travels up to
   "writing {path}: {e}; nothing changed" and the red "Not saved: …" line. One dropped request
   during Apply (3 s timeout) is enough. Breaks the rule in `wifi.rs:8` / `network.rs:6` /
   `wifi-modes.md:83`. Fix: a quiet path for these writes that logs and returns only
   "printf piece N of M to <file>", `e.without_url()`, and a test that a failed piece's error holds
   no part of the password. (Also `trace!` of every query with RUST_LOG=trace.)
3. **Exposure / Gain sliders send control queries during a USB stream** (`device.rs`
   `set_parameter` l.566-578). It sends `0x488 1` plus `0x911` / `0x903` while streaming and never
   checks `ctl.safe_during_stream()`; over USB `manual_exposure` is true (l.202), so the sliders stay
   live during a scan (`ui_panels.rs` ~l.2365/2374, `app.rs` ~l.1860). That is the pattern that
   wedged the extension unit (`0xb08` during the laser stream, usb-modes note §6), untested for
   Full-field / Hybrid. `network_settings` already refuses with DeviceBusy. Fix: refuse (or keep the
   value for the next start) when a stream runs and the link is not safe during a stream; correct
   `2026-12-04-usb-modes.md:117` ("no code sends a query during a Full-field or Hybrid stream").

## Low

4. **A failed read of the Wi-Fi files counts as "file missing = factory default"** (`wifi.rs`
   `read()` l.277; `parse_access_point(None)` = access point on). A 503 / timeout on
   `hostapd.conf` shows the access point as on and lets the "never both off" guard pass on a wrong
   assumption; in `apply` a failed station read can write `#OnOff=disable`. Worst case: both modes
   off after restart, reachable only by cable. Fix: tell missing (`{download:-3}`, `[ -f ]`) from
   unreadable, show "Could not read the Wi-Fi settings", refuse Apply when a read failed.
5. **A typo can lock the scanner out of Wi-Fi** (`scanner_wifi.rs` ~l.63-99). Access point off plus
   a new network in one Apply is accepted over any link; masked passwords with no repeat or show
   toggle; the firmware falls back only for a failing hostapd. `wifi-modes.md` §3 rule 2 says keep
   the access point on or switch only over USB; the code does neither, and the restart hint does
   not mention the USB way back. Fix: require USB (or keep the access point on, or an explicit
   confirmation naming the risk) when the new network is the only way back; show-password toggle;
   restart hint "If the scanner does not show up, connect the USB cable and change it here".
6. **`wifi-modes.md` §3.2 describes the old write method** (one `.part` file with `>>` appends,
   `=` raw). The code writes numbered piece files and escapes `=` because appends arrived out of
   order and a raw `=` drops the command. Update §3.2, and say only USB was tested live.
7. **The new USB shell examples skip the scanner lock** (`usb_dsplog`, `usb_netinfo`,
   `usb_wifi_mode`, `wifi_settings`). `usb_probe` and `start_stream` take `ScannerLock`; these only
   have a "never during a stream" comment, and `usb_dsplog get` is meant to run around scans. Fix:
   `ScannerLock::try_acquire` at the start, exit with the holder's name.
8. **Single Line fill LED: note and code differ** (`2026-12-04-usb-modes.md:337` says
   `min(table level, 38)`; `laser.rs:118` uses a fixed 38, deliberately, pinned by a test). Fix the
   note; mark the Cross floor 120 as measured over USB with General only (`laser.md:224`).
9. **Laser frames with no triangulated points never reach the marker tracker**
   (`scancraft-pipeline/src/lib.rs:272`: `depth.process(frame)?` returns before `p.estimate`). The
   pose guard counts frames for its gates and constant-velocity confirmation; frames it never sees
   (the line on a dark patch every other frame) can keep every marker pose a Prior and the pass
   stuck although markers are visible. Fix: still call the estimator with empty geometry and
   follow a Fixed hint without fusing (slam already supports it, `lib.rs:683`), or let the
   tracker note a frame without an estimate; add a pipeline test.
10. **STATUS.md / HANDOFF say laser + Marker modes work over USB; the app does not offer them**
    (`STATUS.md:47-48`, `HANDOFF.md:15`; `modes.rs:106-117` marks them "Not over USB yet",
    `usb/windows.rs:721` needs `SCANCRAFT_USB_LASER`). Say they run only in `mode_check` with the
    test switch, list enabling them as open, update the stale comment in `modes.rs:104-112`.
11. **HANDOFF §5 / §6 still give the USB state of 2026-12-03** (`HANDOFF.md:426`, `:457`: "Full-field
    HD only, no colour", "colour and Hybrid … open"), contradicting STATUS.md §1.2, open-issues §4.3
    and `pop4_modes_usb`. Update or point to STATUS.md.

## Refuted (for the record)

Restart Scanner without confirmation; password copies left in `/data` by out-of-order cleanup;
`redact()` missing `ssid <name>` lines; double stop after Restart Scanner; colour stream configured
after the mode setup over USB; `usb_netinfo` redaction missing network names; two documents saying no
Wi-Fi switch was done. Each was checked against the code and did not hold or caused no harm.
