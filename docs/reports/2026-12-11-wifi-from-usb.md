# Does the USB work change Wi-Fi? (2026-12-11)

Branch `agent/wifi`, from `agent/session-prep` (`81496d3`). Question from the user: since the POP 4
USB work (`docs/architecture/usb-transport.md`, phases 0-3) the driver, pipeline and app changed
a lot, mostly tested over USB. Does any of it hurt Wi-Fi, and can Wi-Fi gain from it?

Method: code reading of the shared paths (driver `device.rs`, `transport.rs`, `media.rs`,
`keys.rs`, `streams/`, app `app.rs`), git history since 2026-11-28, the status documents, and
unit tests. **No scanner was contacted and no Wi-Fi recording was replayed:** none exists on this
PC (every `capture.json` under `C:\Projects\scancraft-eval\eval\` is USB, there is no `E:` drive).
Recordings looked at: `C:\Projects\scancraft-eval\eval\2026-12-11-buttons\pass-1\capture.json`
(USB, `latest_replaced: 34`, so the newest-frame slot does drop frames in practice).

Classes: **works** = link-independent, Wi-Fi gets it as is; **done now** = changed on this branch,
with a test; **later** = Wi-Fi could gain, not done; **live** = needs a Wi-Fi test at the scanner;
**n/a** = USB only by nature.

## 1. What applies to Wi-Fi

| Change since the USB work | Class | Evidence / what was done |
| --- | --- | --- |
| Frame-drop counters (`20449fe`) | **done now** | Wi-Fi had a hidden stage: `HttpMedia` handed packets to its decode thread through an *uncounted* newest-item slot, so a packet replaced before decoding was lost silently and `capture.json` undercounted. Now `latest_packet_slot` counts into the new `FrameDrops::packet_replaced` (`capture.json` `frames.packet_replaced`, `serde(default)`, old records still read). USB never fills it (its reader decodes straight into the counted frame slot). Tests: `the_packet_slot_counts_the_packets_it_replaces`, `a_one_frame_press_is_seen_although_its_frame_is_replaced`, app `frames_the_driver_dropped_reach_the_capture_record` |
| Scanner button events (`keys.rs`, frame-header.md) | **done now** | Keys were read only for frames that survived both newest-frame slots (and, on Wi-Fi, the packet slot first), and not while paused. A short press holds `b9=01` for 110-320 ms, a few frames. Now the transport reads the button field of **every** frame as it arrives, paused or not: Wi-Fi from the packet itself before the packet slot (`media::peek_header`: JPEG trailer, or the first 128 bytes of a QuickLZ block via the new `QuickLzDecompressor::decompress_prefix`), USB from the raw frame before the pause check (`usb/windows.rs`). `KeyTap` (`keys.rs`) holds the stream's `KeyWatch`; `FrameSender` (`transport.rs`) carries it. A release whose down never arrived counts as the press: on this branch in the app (`ScannerKey::is_press_after`); in the integration with agent/buttons (2026-12-11) that rule was replaced by agent/buttons' driver rule (`KeyWatch` reports the missed press before the release, the app acts on downs only), so there is one rule; its 30 s limit (a release more than 30 s after the down the frame before showed is a new press) moved into `KeyWatch` (`a_release_long_after_the_same_down_is_a_new_press`). Tests: `a_one_frame_press_is_seen_although_its_frame_is_replaced` (incl. paused), `the_header_of_a_packet_is_read_without_decoding_it`, `a_prefix_is_the_start_of_the_whole`, `a_release_without_its_press_reports_the_press_first` (keys.rs, after the merge), device `a_button_press_in_the_frame_header_reaches_the_key_channel` (fake Wi-Fi scanner) |
| JPEG end-marker search vs. the latched press time | **done now** | Four JPEG decoders took the *last* `FF D9` of the packet, trailer included. Trailer bytes 12..15 hold the last press/release time and stay latched for the stream: if they contain `FF D9`, every following frame lost its header (device time 0, no keys) until the next button event. All five decoders now use `media::jpeg_end` (`FF D9 'abcd'` first, the last `FF D9` for packets without a header), as Hybrid already did. Wi-Fi only (USB frames are raw). Test: `an_end_marker_inside_the_trailer_keeps_the_header` (JpegIrPair, IrSlotPairs, DotsAndLines, StripeSpeckle) |
| USB stream watchdog: give up after 30 s, `no_frame_hint` | **done now** | `HttpMedia` reconnected forever and never closed the frame channel, so a scanner switched off or gone from the network mid-capture left the app "capturing" nothing, and the 20 s first-frame error always showed the generic text. Now the task ends after 30 s without a packet (`HTTP_GIVE_UP`, the USB value, longer than the 20 s first-frame wait, so the reconnects of the first stream after a boot still happen), which closes the frame channel and the app ends the capture with its existing "the scanner stopped sending frames"; the last connect / HTTP status / stall error is the hint. The live preview had no handler for this (the worker ended, the view froze under "Live preview", no stop went to the scanner and the RGB task kept reconnecting; USB had the same gap): `poll_updates` now sees the closed channel while previewing, sends the scanner the stop (`stop_preview`, which also ends the RGB task) and says "Live preview ended: the scanner stopped sending frames"; Live Preview starts it again (`a_preview_whose_stream_ends_by_itself_is_stopped_and_said`). Behaviour change for Wi-Fi: before, both the preview and a capture reconnected for as long as it took and recovered from a dropout longer than 30 s; now a capture ends after 30 s (intended) and so does the preview. The request wait is limited only by that deadline (no new timeout on the working path). Tests with local listeners: `an_http_error_gives_a_hint_and_the_stream_is_given_up` (503), `a_refused_connection_gives_a_hint_and_the_stream_is_given_up`, `a_stream_that_falls_silent_is_given_up`, `the_give_up_limit_is_longer_than_the_first_frame_wait` |
| VCSEL USB layout rule in `slot_pairs` | **done now** | The "two empty left slots = USB rectified pair" rule ran on Wi-Fi frames too: a frame whose left camera saw only black became two right-camera images marked rectified. The rule now applies only to raw USB frames: `decode_planes` (the USB reader) and blocks stored uncompressed (how USB recordings store frames, `usb::windows::stored_packet`); compressed QuickLZ and JPEG packets (Wi-Fi) keep the two-exposures rule. Test: `a_dark_left_camera_over_wifi_is_not_the_usb_vcsel_layout`; the USB tests are unchanged and pass |
| Auto live preview after connect and after Stop (`dfa39e1`) | **done now (switch) + live** | The preview is Full-field HD with the RGB stream, so after a laser / VCSEL / Hybrid capture it adds a format switch (DSP reload), a depth and an RGB stream start, and the switch back at the next capture, on the link where stream starts and stops wedged the media server before (HANDOFF §3). Tested over USB only. Now over Wi-Fi the preview starts on its own after a stop only when the capture was Full-field HD; `SCANCRAFT_WIFI_AUTO_PREVIEW=1` restores the USB behaviour. After connecting it still starts (Full-field, as before the first capture). USB and the simulator unchanged. Test: `the_preview_after_a_stop_depends_on_link_and_light` (`stream_status.rs`). The 2026-12-07 Wi-Fi matrix already showed Full-field after VCSEL/Hybrid/laser runs is healthy (14/14, `scan-modes.md`), so the switch can probably be turned on after one live check (§2) |
| Scan Setup texts: Full-field "About 13 fps" | **works (no change)** | The claim that Wi-Fi runs Full-field at ~6.5 fps is from firmware v5.3.94 (2026-11-01). On v5.3.99 the 2026-12-07 Wi-Fi regression check measured 12.5-12.7 fps (14.0 with Color), the USB table 12.2-12.8 (`docs/architecture/scan-modes.md`, Wi-Fi regression check table). "About 13 fps" is right on both links; `the_usb_table_carries_the_same_texts` stays |
| Laser frame time `0x910` (`streams/laser.rs`, `lines_dots.rs`) | **works** | Link-aware already: Wi-Fi sends Revo's rates (`FRAME_US_WIFI` 11000 / 10000), USB 33000 (`laser_frame_us`, `lines_dots::frame_us`, chosen by `Control::safe_during_stream`). Wi-Fi values unchanged since the 2026-12-07 matrix |
| 100 fps laser (`0x910 7000`) | **later + live** | Test switch `SCANCRAFT_LASER_FRAME_US` works on both links. Over USB the second start at 7000 hung the scanner; over Wi-Fi never tried. Not a default for Wi-Fi without a live test |
| Cross Lines + Color stream (`lines_dots.rs`) | **works** | Same decoder on both links (JPEG over Wi-Fi via `decode_dots_and_lines`, raw over USB); now with the safer end-marker search |
| Start stages / progress text (`events.rs`, `connect_with_progress`) | **works** | Reported in `device.rs` for both links; `HttpMedia::set_progress` reports `ReopeningStream` while the first frame is awaited |
| First-frame wait and its timing logs | **works** | `first_frame_timeout` gives Wi-Fi the 20 s default (`SCANCRAFT_USB_FIRST_FRAME_WAIT` is USB only); the "first frame before / during / after the trigger mode" log lines are in shared `device.rs` |
| Sleeps between preisp messages | **works** | Over HTTP each `preisp` still waits 40 ms after the CGI call (`control.rs`); USB sends whole blocks via `preisp_direct`. Wi-Fi sequence unchanged |
| Frame pool, parallel preparers, serial step (`PreparedGeometry`, `MetroPairer`, `FrameFeed`) | **works** | Pipeline, after the driver; link-independent. Wi-Fi gains as is (more frames processed per second in heavy modes) |
| Compressed recordings (`SCANCRAFT_RECORD_COMPRESS`) | **works** | `scancraft_driver::recording`, used by `HttpMedia` through `RawRecorder` like USB; replay reads both |
| Continue / Same position locating | **works** | App and tracker only |
| Scanner key decoding on Wi-Fi at all | **works** | Before this branch too: the JPEG trailer and the QuickLZ frame start both carry the header, decoded by `FrameDecoder` (`decode_jpeg_*`, `decode_planes`) |
| USB-only phases (extension unit, HID, Media Foundation reader, `0x3001 6` after VCSEL) | **n/a** | `usb/` |

Also fixed while there: `QuickLzDecompressor` read the decompressed length of a block with the
short (3-byte) header from the wrong bytes (QuickLZ's short header is one byte each); no real frame
uses it (all are far above 255 bytes), the prefix test covers it now.

## 2. Live Wi-Fi checks for the next scanner session

USB cable unplugged, scanner on Wi-Fi, this branch's build. One client at a time (HANDOFF §3).

1. **Buttons over Wi-Fi.** Full-field HD capture; press each button briefly (a tap) and once held.
   Look at the log: one `scanner key:` line per change, `scanner button: … down` and `… up`; a tap
   that shows `the press of this release was not seen` is the fallback working.
   Pause the capture, press Play: the press must still appear in the log.
2. **Drop counters.** After a VCSEL and a Hybrid capture of ~20 s, open `capture.json`:
   `frames.packet_replaced` is the number of packets that never got decoded (new; expected > 0 in
   JPEG-heavy modes on a slow PC). Compare with `latest_replaced`.
3. **Watchdog.** During a Full-field capture over Wi-Fi switch the scanner off (or take the PC
   off the network). Within about 30 s the capture must end with "the scanner stopped sending
   frames"; the log ends with `media stream: no frame for 30 s, giving up (…)`. Then power the
   scanner on and reconnect. The same with the live preview running (no capture): within about
   30 s the status says "Live preview ended: the scanner stopped sending frames" and the log
   shows `live preview: the frame stream ended without a stop; stopping the scanner`.
4. **Auto preview after a laser capture.** Cross Lines + Marker capture, Stop: over Wi-Fi the
   preview stays off (log `live preview: not started on its own after a CrossLines capture over
   Wi-Fi`) and a toast says to click Live Preview. **With the integration's scanner buttons**
   (agent/buttons): Play starts a capture only from the live preview, and with no stream running
   no button reaches the app at all, so after a laser, VCSEL or Hybrid capture over Wi-Fi the
   scanner's Play does nothing (no toast either) until Live Preview is clicked on the PC. Check
   that once, then decide whether the switch becomes the default. Then, with `SCANCRAFT_WIFI_AUTO_PREVIEW=1`, three Cross Lines captures in a row with
   the preview starting after each: watch the start times in the log and whether the media
   server ever stalls ("media stream stalled, reconnecting"). Also note the Full-field fps in the
   preview with the RGB stream running. If all three are clean, the switch can become the default.
5. Optional: `SCANCRAFT_LASER_FRAME_US=7000` over Wi-Fi, one Cross Lines capture per power-up only
   (over USB the second start at 7000 hung the scanner).

## 3. Tests

Run with `TEMP`/`TMP` in `C:\Projects\scancraft-target-wifi\tmp-tests` (the user's app holds the
scanner lock), never against the scanner. Results are in the commit message of this branch.
`app::tests::a_stop_keeps_the_frame_the_worker_had_queued_in_the_capture_files` is timing-dependent
on the base too: the stop's capture write waits up to 30 s for the recorders and the test's own wait
is also 30 s (a debug run showed `ended` still false after 30.0 s on this branch while the test
passed); it failed in 3 of 4 runs here and passed once alone; unrelated to these changes.

## 4. Open

- No Wi-Fi recording on this PC, so no before/after replay; everything above is unit-tested only.
  A short Wi-Fi recording of each mode (`raw.bin` with `capture.json` saying Wi-Fi) would let later
  changes be replayed offline.
- `packet_replaced` is not shown in the app, only in `capture.json` and the log line at the end of
  a capture.
- Auto preview over Wi-Fi after non-Full-field captures: off until check 4 is done.
