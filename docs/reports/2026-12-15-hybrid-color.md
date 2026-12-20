# Hybrid HD capture and turntable support, 2026-12-15

[Review 2](#review-2) records the current startup sequences and turntable retry behavior.

The POP 4 owner's USB recording showed the box at 210–260 mm. With a 150–600 mm replay window,
88% of the first frames' points fell in 200–260 mm and most of the rest were background at
440–480 mm. ScanCraft's 250 mm near limit left 2–13 k fused points in the turntable passes,
compared with 400–750 k handheld. The device recommended 150–400 mm. Revo Scan 6's SDK log of
2026-12-15 showed `0x707 200 600` on every Hybrid HD start. Recordings and SDK logs remain private.

## Turntable support

Feature and Color turntable passes pool their initial depth frames as before. Region estimation
requires an up-facing plane with enough inliers, object points near the plane, and a nearby
two-dimensional patch of that plane. The support checks use visible low points around the object
and reject apparently supporting planes with a substantial foreground surface underneath.
Without confident support, the filter logs that it is capturing without a crop and forwards the
unmodified cloud and depth after initialization, retaining the depth-window points for tracking
and fusion. The fallback stays in effect for the pass.
Marker and Global Marker retain their existing region and marker-assisted acquisition logic.
[Pipeline selection](../../crates/scancraft-pipeline/src/lib.rs#L1388) ·
[Region estimation](../../crates/scancraft-pipeline/src/turntable.rs#L1415) ·
[Filter fallback](../../crates/scancraft-pipeline/src/turntable.rs#L1112)

## Depth window

- Hybrid presets and the displayed distance use 200–600 mm for General, Dark and Face.
  [Hybrid presets and writes](../../crates/scancraft-driver-revopoint/src/streams/hybrid.rs#L24) ·
  [Mode text](../../crates/scancraft-driver-revopoint/src/mode_texts.rs#L108)
- Mode selection applies that window even when retaining a manual exposure and gain override.
  Switching back from the default Hybrid window restores Full-field's preset window. Reset
  uses the selected mode's preset.
  [Mode selection](../../apps/scancraft/src/app.rs#L1873) ·
  [Preset reset](../../apps/scancraft/src/app.rs#L1972)
- The capture worker passes the selected window into HybridStereoDepth. The same limits set
  the disparity bounds, reject out-of-window depth and bound cloud back-projection. Explicit
  replay ranges still work.
  [Capture worker](../../apps/scancraft/src/worker.rs#L584) ·
  [Depth source](../../crates/scancraft-pipeline/src/hybrid.rs#L13) ·
  [Disparity search](../../crates/scancraft-hybrid/src/lib.rs#L141)
- Full-field HD continues to use its 250–500 mm on-device preset. VCSEL Rapid already uses
  200–600 mm in the preset, command and host range limit. Cross Lines and Single Line use laser
  triangulation, with their own DSP windows (200–600 mm in the usual starts and 200–350 mm in one
  experimental Single Line path). Cross Lines + Color already sets 200–600 mm for the combined
  stream and uses the VCSEL-range host matcher for the dots.

### Host matcher measurement

A release build ran the Hybrid matcher on synthetic 640×512 dot and four-phase fringe pairs,
using a 742.28 px focal length, 118.58 mm baseline and 152 px disparity offset. Twenty timed
frames per window alternated on the same 300 mm scene after warm-up (four Rayon threads).

| Window | Guarded disparity bounds | Padded search bins | Median processing time |
| --- | ---: | ---: | ---: |
| 250–500 mm | 23 to 202 px | 192 | 97.8 ms |
| 200–600 mm | −7 to 290 px | 304 | 108.3 ms |

The new window produced 181,271 valid pixels on a 230 mm plane and 303,420 on a 550 mm plane.
The old window produced zero for each. The 10.5 ms median difference measures host processing
on this sandbox and fixture. Scanner frame delivery and paired RGB throughput still need live
measurement.

## Command order

The main start retains the order
`close_stream_all` → display geometry → output format → open depth reader → `set_trigger_mode=0`
→ receive the first depth packet → DSP setup. Hybrid is display type 10 and output format 5.
[Main start](../../crates/scancraft-driver-revopoint/src/device.rs#L471)

Hybrid HD General preset, default transport settings on the base, both Feature and Color:

```text
0x707 250 500 → 0x48d 80 → 0x488 0 → 0x911 3000 → 0x903 0x10
→ 0xb1b 65 → 0xb11 6000 → 0x910 7000 → 0xb1c 18000 → 0xb03 0 → 0xb04 1
```

Hybrid HD + Color now follows the DSP order from the 2026-12-15 Revo Scan 6 USB SDK log:

```text
0x707 200 600 → 0x48d 80 → 0x488 0 → 0x911 3000
→ 0xb1b 65 → 0xb11 6000 → 0x910 7000 → 0x911 3000 → 0xb1b 65
→ 0xb1c 18000 → 0xb04 1 → 0xb03 1 → 0xb02 0 → 0xb12 255
[configure RGB and start its reader]
→ 0xb03 1 → 0xb02 0 → 0xb12 255 → 0x481 1 → 0xb04 1
```

Hybrid HD + Feature keeps the base default order, with `0x707 200 600` and `0xb11 11000`.
The existing USB Feature test switch uses the Revo order with the repeated exposure and
`0xb1b` writes, `0xb11 11000`, and `0xb04 1 → 0xb03 0 → 0xb04 1` at the end. On the base,
that switch used the same register values except for `0x707 250 500`. Dark and Face retain
their exposure and gain values. The Revo-order starts emit gain only for these two presets.

| Scan path | RGB fill on base | RGB fill now |
| --- | --- | --- |
| Hybrid + Color | Explicit off | Enable, set manual control and level 255, repeat at RGB reader start |
| Hybrid + Feature, including RGB texture | Explicit off | Explicit off |
| Full-field HD + Color | Explicit off | Same fill sequence as Hybrid Color |
| Full-field HD + Marker / Global Marker with RGB texture | Explicit off | Explicit off |
| VCSEL Rapid + Color | Explicit off | Same fill sequence |
| Cross Lines + Color (lines and dots) | No enable | Same fill sequence |
| Cross Lines / Single Line + Marker / Global Marker with RGB texture | Explicit off | Explicit off |
| Other Feature scans, depth-only scans and preview | Off | Off |

The RGB start sets RGB resolution, auto exposure, the 9 ms exposure limit and automatic white
balance before opening its reader. The white fill writes run during Color tracking startup.
Feature, Marker and Global Marker use the depth mode's illumination settings for optional
RGB texture. A failed RGB camera setup switches white fill off and allows the depth stream to
continue. A failed LED or projector trigger write invokes
normal stream shutdown. [RGB start](../../crates/scancraft-driver-revopoint/src/device.rs#L624) ·
[White fill writes](../../crates/scancraft-driver-revopoint/src/color_stream.rs#L157)

`set_trigger_mode=0` already started frame delivery on the base. It did not issue
`proj_create_trigger`. The explicit `0x481 1 → 0xb04 1` is scoped to Hybrid + Color, the
mode with direct log evidence. The shared stop already sent
`0x483 → 0xb04 0 → 0xb01 0 → 0xb03 0 → close_stream_all` while the streams were held.
That sequence serves both the base and the updated modes.
[Shared stop](../../crates/scancraft-driver-revopoint/src/control.rs#L356)

## Verification

With only the respective regression tests added, base `1f646fa` reproduced all three faults:

| Base regression | Observed failure |
| --- | --- |
| Hybrid depth window, app | Got 250–500 mm when choosing Hybrid HD |
| RGB mode commands, fake scanner | Hybrid Color sent zero white LED enable writes, expected two |
| Face and background with no visible table, pipeline | Fitted a false plane with normal approximately (0, −0.08, 1.00) and returned a crop |

Each base run reported `test result: FAILED. 0 passed; 1 failed`.


The requested five-package release command passed 420 tests with 0 failures,
5 ignored and 3 filtered tests. All test names containing `discovery` were excluded.

```sh
cargo test --release --no-fail-fast -p scancraft-pipeline -p scancraft-driver \
  -p scancraft-driver-revopoint -p scancraft-slam -p scancraft-color -- --skip discovery
```

| Target | Release summary |
| --- | --- |
| scancraft-color | `test result: ok. 9 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 1.23s` |
| scancraft-driver | `test result: ok. 61 passed; 0 failed; 0 ignored; 0 measured; 1 filtered out; finished in 7.91s` |
| scancraft-driver-revopoint | `test result: ok. 168 passed; 0 failed; 2 ignored; 0 measured; 1 filtered out; finished in 45.05s` |
| Discovery integration binary (filtered) | `test result: ok. 0 passed; 0 failed; 0 ignored; 0 measured; 1 filtered out; finished in 0.00s` |
| scancraft-pipeline | `test result: ok. 75 passed; 0 failed; 2 ignored; 0 measured; 0 filtered out; finished in 4.95s` |
| Pipeline mock turntable | `test result: ok. 15 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 114.68s` |
| Pipeline turntable table markers | `test result: ok. 10 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 40.41s` |
| scancraft-slam | `test result: ok. 69 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 13.27s` |

App filters ran with `cargo test --release -p scancraft <filter> -- --skip discovery`.

| Filter | Release summary |
| --- | --- |
| `hybrid_depth_window` | `test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 654 filtered out; finished in 0.21s` |
| `preset` | `test result: ok. 2 passed; 0 failed; 0 ignored; 0 measured; 653 filtered out; finished in 0.09s` |
| `the_shown_vcsel_range` | `test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 654 filtered out; finished in 0.00s` |
| `turntable_passes_with_feature_and_marker_tracking` | `test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 654 filtered out; finished in 61.54s` |

`cargo clippy --release -p scancraft -p scancraft-pipeline -p scancraft-driver-revopoint --no-deps`
exited successfully with warnings on existing code. `git diff --check` passed.

## Review

- White fill is scoped to Color tracking. Wi-Fi Cross Lines + Marker sends the LED-off command
  seen in the 2026-11-10 DSP log. The Full-field Marker + colour capture has its own LED and
  exposure sequence, including `0xb11 6000` and `set_aeMaxExp=4`. The current Full-field marker
  paths use their existing exposure and keep white fill off, including Global Marker map
  capture. The fake scanner checks Feature, Marker and Global Marker texture starts with the
  RGB reader open, as well as Color startup and reader-held stop ordering.
  [Driver](../../crates/scancraft-driver-revopoint/src/device.rs#L932) ·
  [Command test](../../crates/scancraft-driver-revopoint/src/device.rs#L1555) ·
  [Map capture](../../apps/scancraft/src/worker.rs#L557) ·
  [Laser log](../protocol/laser.md#same-day-later-lasers-work-with-revos-marker-mode-sequence) ·
  [Full-field capture](../protocol/captures/2026-11-01-revo-modes-capture.md#L56)
- Automatic Feature and Color crops require an up component of at least 0.5. A substantial
  nearby foreground surface below the original fit vetoes that fit, even when a protrusion or
  wall supplies points above it. Ray-cast tests exercise a box near a wall, a capped box and a
  vertical face tilted 22 degrees in the sensor frame. Each checks that initialization
  forwards the original depth and cloud without a turntable crop. Fixtures use the same
  depth-window back-projection as Hybrid, with the flying-pixel filter disabled.
  [Orientation and plane fit](../../crates/scancraft-pipeline/src/turntable.rs#L1428) ·
  [Foreground veto](../../crates/scancraft-pipeline/src/turntable.rs#L1587) ·
  [Ray-cast regressions](../../crates/scancraft-pipeline/src/turntable.rs#L2448)
- The 25 mm proximity check looks for inliers near the visible low object samples. A wide opaque
  object can hide the centre of its footprint. The original inlier count and two-dimensional
  spread requirements still apply to the plane. When the main fit is rejected, the estimator
  can evaluate one lower plane within 10 degrees of it. The lower plane must pass the same
  checks, with its inlier count measured against the original sample. A rotated opaque box on
  a platter over a visible desk and a 160 mm-diameter cylinder on a 200 mm platter with no desk
  visible exercise the support check during initialization.
  [Lower plane search](../../crates/scancraft-pipeline/src/turntable.rs#L1451) ·
  [Proximity check](../../crates/scancraft-pipeline/src/turntable.rs#L1610) ·
  [Opaque object tests](../../crates/scancraft-pipeline/src/turntable.rs#L2501)

The regression baseline is `288c872`, the tip reviewed in the independent review. With the new
assertions alone, the fake scanner logged two white LED enables in Full-field Marker instead of
the expected zero. The three table-free scenes returned crops and the two opaque-object scenes
returned no region. With the fixes, the table-free scenes forwarded their depth and cloud
unchanged and the supported-object scenes produced a crop on the visible support.

| Focused comparison | Release summary |
| --- | --- |
| Driver on review baseline | `test result: FAILED. 0 passed; 1 failed; 0 ignored; 0 measured; 170 filtered out; finished in 14.91s` |
| Turntable on review baseline | `test result: FAILED. 44 passed; 5 failed; 0 ignored; 0 measured; 33 filtered out; finished in 0.52s` |
| Turntable with fixes | `test result: ok. 49 passed; 0 failed; 0 ignored; 0 measured; 33 filtered out; finished in 0.49s` |

The five-package release command above passed 425 tests with 5 ignored and 3 filtered.
The fake-scanner command test passed in the driver suite.

| Target | Release summary |
| --- | --- |
| scancraft-color | `test result: ok. 9 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.94s` |
| scancraft-driver | `test result: ok. 61 passed; 0 failed; 0 ignored; 0 measured; 1 filtered out; finished in 7.22s` |
| scancraft-driver-revopoint | `test result: ok. 168 passed; 0 failed; 2 ignored; 0 measured; 1 filtered out; finished in 56.21s` |
| scancraft-pipeline | `test result: ok. 80 passed; 0 failed; 2 ignored; 0 measured; 0 filtered out; finished in 3.39s` |
| Pipeline mock turntable | `test result: ok. 15 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 53.36s` |
| Pipeline turntable table markers | `test result: ok. 10 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 22.62s` |
| scancraft-slam | `test result: ok. 69 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 8.84s` |

App checks ran with `cargo test --release --no-fail-fast -p scancraft <filter> -- --skip discovery`.

| App filter | Release summary |
| --- | --- |
| `hybrid_depth_window` | `test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 654 filtered out; finished in 0.05s` |
| `preset` | `test result: ok. 2 passed; 0 failed; 0 ignored; 0 measured; 653 filtered out; finished in 0.02s` |
| `the_shown_vcsel_range` | `test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 654 filtered out; finished in 0.00s` |
| `turntable_passes_with_feature_and_marker_tracking` | `test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 654 filtered out; finished in 54.35s` |

Release Clippy completed with existing warnings.

## Hardware checks

On a POP 4 over USB, start Hybrid HD + Color with the box around 210–260 mm. Verify
`0x707 200 600`, depth coverage, actual white fill and colour exposure, and that
`0x481 1 → 0xb04 1` keeps paired frames flowing. Stop and start another pass to verify
`0x483` precedes emitter shutoff and close, the white LED goes out, and the media server
accepts the next start. Compare Hybrid Feature with the LED off and check the same box
both with a visible platter and with the platter outside the frame. Check Color tracking with
white fill and Marker/Global Marker RGB texture capture with the white LED off on supported
Wi-Fi and USB paths.

## Follow-up

The owner saw **Scanning Distance 250–500 mm** in Revo Scan 6 while the Hybrid HD + Color DSP log
sent `0x707 200 600`. ScanCraft keeps its existing 200–600 mm device and host capture window.

The Scan stage now shows a vertical distance histogram beside the live Camera View. It bins up
to 1,024 distance samples into 32 bins, caches the result for the frame, and shows the shares of
valid samples below and above the scale. Preview uses the scanner's existing Full-field depth
stream. Capture samples on-device depth before the live AI mask, or samples triangulated laser
points before the turntable crop. Hybrid and VCSEL use a separate small rectified stereo image
with a 130–1000 mm diagnostic search. That search feeds the display and leaves capture and fusion
at their configured range. The display says “No depth samples” when none are available. Firmware
and laser matching can discard returns before they reach the app.
[Histogram](../../apps/scancraft/src/distance_histogram.rs#L60) ·
[Stereo telemetry](../../apps/scancraft/src/worker.rs#L312) ·
[Camera View](../../apps/scancraft/src/ui_viewport.rs)

The 250–500 mm scale uses the owner's reference edges at 250, 290, 350, 400, 460 and 500 mm.
The 200–600 mm scale uses 200, 250, 350, 400, 500 and 600 mm, retaining 350 and 400 mm as
the internal marks. Other scales use the reference band's proportions.

The owner confirmed that Revo's turntable settings drive the accessory. ScanCraft's Feature and
Color modes decide on automatic turntable support at the first usable geometry frame.
An uncropped pass uses the same dense frame preparation, IMU prior, registration and fusion as
handheld. Marker modes keep their pooled initialization. The simulator regression removes table
and platter returns, keeps moving objects visible, and supplies the same 12 frames to handheld
and turntable pipelines. It checks each tracking state, keyframe and pose for Feature and Color.
On `dd5f560` the serial comparison failed because the turntable pipeline withheld the first frame.
[Mode setup](../../crates/scancraft-pipeline/src/lib.rs#L1427) ·
[Simulator regression](../../crates/scancraft-pipeline/tests/mock_turntable.rs#L524)

The five-package release command above passed 426 tests with 5 ignored and 3 filtered.

| Target | Release summary |
| --- | --- |
| scancraft-color | `test result: ok. 9 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 1.12s` |
| scancraft-driver | `test result: ok. 61 passed; 0 failed; 0 ignored; 0 measured; 1 filtered out; finished in 7.26s` |
| scancraft-driver-revopoint | `test result: ok. 168 passed; 0 failed; 2 ignored; 0 measured; 1 filtered out; finished in 56.01s` |
| scancraft-pipeline | `test result: ok. 80 passed; 0 failed; 2 ignored; 0 measured; 0 filtered out; finished in 3.95s` |
| Pipeline mock turntable | `test result: ok. 16 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 56.78s` |
| Pipeline turntable table markers | `test result: ok. 10 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 25.50s` |
| scancraft-slam | `test result: ok. 69 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 7.93s` |

App checks ran with `cargo test --release --no-fail-fast -p scancraft <filter> -- --skip discovery`.

| App filter | Release summary |
| --- | --- |
| `hybrid_depth_window` | `test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 657 filtered out; finished in 0.08s` |
| `preset` | `test result: ok. 2 passed; 0 failed; 0 ignored; 0 measured; 656 filtered out; finished in 0.03s` |
| `the_shown_vcsel_range` | `test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 657 filtered out; finished in 0.00s` |
| `turntable_passes_with_feature_and_marker_tracking` | `test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 657 filtered out; finished in 57.12s` |
| `distance` | `test result: ok. 3 passed; 0 failed; 0 ignored; 0 measured; 655 filtered out; finished in 0.00s` |
| `camera_inset` | `test result: ok. 2 passed; 0 failed; 0 ignored; 0 measured; 656 filtered out; finished in 0.03s` |

### Simulator stereo timing

The Hybrid simulator rendered a 300 mm plane with a 640×512 speckle pair and four-phase
fringes. The release timing used four Rayon threads and alternated windows for 20 timed frames
each after two warm-up frames per window.

| Window | Median ms/frame | Min–max ms/frame |
| --- | ---: | ---: |
| 250–500 mm | 77.6 | 71.9–113.2 |
| 200–600 mm | 85.9 | 76.9–107.1 |

The wider search added 8.3 ms per frame at the median, about 11% on this sandbox. The timing
covers the full-resolution stereo call. The display estimator runs separately.

```sh
RAYON_NUM_THREADS=4 cargo test --release --no-fail-fast -p scancraft-hybrid \
  measure_capture_windows -- --ignored --nocapture
```

[Timing fixture](../../crates/scancraft-hybrid/src/lib.rs#L290)

### Live display check

The Linux release build and Clippy completed. Clippy reported existing warnings. The separate
Hybrid and driver-template release run passed 9 tests with 1 ignored timing fixture. A simulator run through the new `shotdistance` step produced screenshots in live
preview and active capture. On the 250–500 mm scale the preview showed 49% too near, and the
capture frame showed 45% too near. A second preview with Hybrid HD + Color selected showed
the 200, 250, 350, 400, 500 and 600 mm marks.

```sh
scancraft --mock --auto 'size:1400,900,stage:scan,shotdistance:preview.png,start,shotdistance:capture.png,stop,quit'
```

[Automation step](../../apps/scancraft/src/dev.rs)

## Review 2

### POP 4 startup by link

The Revo trigger and repeat writes come from the 2026-12-15 USB log. The 2026-11-07 Wi-Fi
Cross Lines + Color log has `0xb11 6000` and white fill. The available VCSEL and Full-field
Color logs lack a mode-specific white LED-on sequence. The Full-field Marker + colour log
covers a different tracking mode. [Colour protocol](../protocol/color.md#4-scancraft-implementation) ·
[Wi-Fi capture](../protocol/captures/2026-11-01-revo-modes-capture.md#L43) ·
[Cross Lines sequence](../protocol/laser.md#2026-11-10-firmware-v5399)

The table compares the branch before this round (`d09628b`) with the current startup after
the first depth packet. **Fill** is `0xb03 1 → 0xb02 0 → 0xb12 255`. Existing RGB setup
commands and the ordered reader-held stop remain in use.

| Mode and link | Before | Current |
| --- | --- | --- |
| Hybrid Color, Wi-Fi | USB order, fill twice and `0x481 1 → 0xb04 1` | `0x707 200 600 → 0x48d 80 → 0x488 0 → exposure → gain → 0xb1b 65 → 0xb11 6000 → 0x910 7000 → 0xb1c 18000 → fill → 0xb04 1`, then open RGB |
| Hybrid Color, USB | USB order omitted General gain, then fill and trigger immediately after requesting the RGB reader | `0x707 200 600 → 0x48d 80 → 0x488 0 → exposure → gain → 0xb1b 65 → 0xb11 6000 → 0x910 7000 → exposure → 0xb1b 65 → 0xb1c 18000 → 0xb04 1 → fill`, open RGB, wait for the first decoded RGB frame, then `fill → 0x481 1 → 0xb04 1` |
| Hybrid Feature, Wi-Fi / USB | `0xb11 11000` and LED off on both | `0xb11 6000` on Wi-Fi, `0xb11 11000` on USB. Both use LED off. The optional measured USB Revo Feature sequence retains its repeated setup |
| Cross Lines Color, Wi-Fi | `0xb11 6000`, fill before and after RGB setup | `0xb11 6000`, fill once during depth setup before RGB starts |
| Cross Lines Color, USB | `0xb11 6000`, fill before and after RGB setup | `0xb11 6000`, existing projector and RGB setup with no white-fill writes |
| Full-field / VCSEL Color, Wi-Fi and USB where offered | Existing depth-mode timing and two fill sequences | Existing depth-mode setup with white fill off |
| Texture-only Feature, Marker and Global Marker | Depth-mode settings and white fill off | Depth-mode settings and white fill off |

Hybrid Color writes `0x903 gain*0x10` on both links, including `0x903 0x10` for General.
A missing first RGB frame during USB Hybrid startup times out and uses normal shutdown with
the readers still held. [Hybrid setup](../../crates/scancraft-driver-revopoint/src/streams/hybrid.rs#L54) ·
[RGB startup](../../crates/scancraft-driver-revopoint/src/device.rs#L624)

### Turntable support

An unsupported Feature/Color pass keeps the whole geometry from the first usable frame. It
tries the same support checks every fifth usable frame until it finds support or the tracked
orientation has changed by about 30 degrees. A simulator frame with a retry took 3.42 ms in a
focused release run, including back-projection and filtering. A later crop keeps points and
keyframes already fused, both live and in replay. A turntable pass treats the scanner as
static for the IMU even while uncropped. Handheld comparison tests use the POP 4's current
configuration without an active IMU prior.
[Support retries](../../crates/scancraft-pipeline/src/turntable.rs#L1160) ·
[Pipeline state](../../crates/scancraft-pipeline/src/lib.rs#L1289)

A ray-cast wide box and 30 mm platter reproduced the foreground veto on a real platter.
A verified circular rim now excludes the concentric skirt and the desk outside it from the
veto. Foreground inside the rim still counts, and the box-face refusal tests pass. The default
minimum up component of 0.5 requires the support normal to be within 60° of the image's up
axis. When a fitted candidate passes the other support checks and fails on tilt, the log
reports its up component and the required minimum.
[Support checks](../../crates/scancraft-pipeline/src/turntable.rs#L1498)

Scan shows “Turntable: no table found, keeping the whole view” when the pass is uncropped
and no tracking warning takes priority. The capture record logs when support is missing and
when the crop starts. [Scan status](../../apps/scancraft/src/ui_viewport.rs#L344) ·
[Capture event regression](../../apps/scancraft/src/worker.rs#L1796)

### Recorded Hybrid histogram diagnostic

```sh
SCANCRAFT_HISTOGRAM_PASS=/path/to/pass SCANCRAFT_HISTOGRAM_FRAMES=20 \
cargo test --release --no-fail-fast -p scancraft recorded_hybrid_distance_histogram -- --ignored --nocapture --skip discovery
```

The diagnostic opens `raw.bin` with `calibration/camparam.yaml`, reads the capture window
when recorded, and reports valid samples, diagnostic median, below-window and above-window
shares, the full-resolution stereo median, and diagnostic milliseconds for each frame.
With no pass path it runs the synthetic range check. The recorded speckle check and live
USB/Wi-Fi validation remain open. [Diagnostic](../../apps/scancraft/src/worker.rs#L2528)

### Verification

The baseline run at `d09628b` used the regression assertions without the fixes. It reproduced
the Wi-Fi trigger and repeated fill, the premature USB commands, the gain and frame-time
discrepancies, the missing late crop, the 30 mm skirt veto and the uncropped IMU setting.

| Focused suite | Baseline | Updated |
| --- | --- | --- |
| Fake RGB startup | `test result: FAILED. 1 passed; 3 failed; 0 ignored; 0 measured; 170 filtered out; finished in 6.12s` | `test result: ok. 4 passed; 0 failed; 0 ignored; 0 measured; 170 filtered out; finished in 40.41s` |
| Hybrid projector setup | `test result: FAILED. 0 passed; 2 failed; 0 ignored; 0 measured; 172 filtered out; finished in 0.00s` | `test result: ok. 2 passed; 0 failed; 0 ignored; 0 measured; 172 filtered out; finished in 0.01s` |
| Turntable | `test result: FAILED. 49 passed; 3 failed; 0 ignored; 0 measured; 33 filtered out; finished in 0.46s` | `test result: ok. 53 passed; 0 failed; 0 ignored; 0 measured; 33 filtered out; finished in 0.48s` |

The five-package release suite above passed 433 tests with 5 ignored and 3 filtered.

| Target | Release summary |
| --- | --- |
| scancraft-color | `test result: ok. 9 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 1.01s` |
| scancraft-driver | `test result: ok. 61 passed; 0 failed; 0 ignored; 0 measured; 1 filtered out; finished in 7.38s` |
| scancraft-driver-revopoint | `test result: ok. 171 passed; 0 failed; 2 ignored; 0 measured; 1 filtered out; finished in 61.04s` |
| scancraft-pipeline | `test result: ok. 84 passed; 0 failed; 2 ignored; 0 measured; 0 filtered out; finished in 3.71s` |
| Pipeline mock turntable | `test result: ok. 16 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 82.78s` |
| Pipeline turntable table markers | `test result: ok. 10 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 32.89s` |
| scancraft-slam | `test result: ok. 69 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 9.18s` |

The pre-fix app test also failed on the missing capture event. App checks used
`cargo test --release --no-fail-fast -p scancraft <filter> -- --skip discovery`.

| App filter | Release summary |
| --- | --- |
| `hybrid_depth_window` | `test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 659 filtered out; finished in 0.07s` |
| `preset` | `test result: ok. 2 passed; 0 failed; 0 ignored; 0 measured; 658 filtered out; finished in 0.02s` |
| `the_shown_vcsel_range` | `test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 659 filtered out; finished in 0.00s` |
| `turntable_passes_with_feature_and_marker_tracking` | `test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 659 filtered out; finished in 50.59s` |
| `distance` | `test result: ok. 3 passed; 0 failed; 1 ignored; 0 measured; 656 filtered out; finished in 0.00s` |
| `camera_inset` | `test result: ok. 2 passed; 0 failed; 0 ignored; 0 measured; 658 filtered out; finished in 0.02s` |
| `unsupported_turntable` | `test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 659 filtered out; finished in 1.19s` |
| `recorded_hybrid_distance_histogram --ignored` (synthetic fallback) | `test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 659 filtered out; finished in 0.00s` |

The release app build and Clippy completed. Clippy reported existing warnings.

### Camera View footprint and stop snapshot

The Scan-stage histogram shares the pre-existing Camera View image column. The live texture
fits into the portion beside the histogram with its original aspect ratio. The card keeps
its width and height budget, with settings beside the image in wide windows and above it in
narrow windows. The two existing footprint assertions are unchanged. The chart regression
also checks the fitted texture and outside-window labels at both widths. Long live-mask
captions wrap within the fitted image, with the full message available on hover if clipped.
[Camera View](../../apps/scancraft/src/ui_viewport.rs#L1245) ·
[Layout tests](../../apps/scancraft/src/app.rs#L6970)

The stop test uses simulated Full-field depth, so the histogram samples the depth image
over a bounded 32×32 grid. Sampling a synthetic 640×512 image took 2.44 µs median in
1,000 release measurements. The tracker lock still holds the queued frame. The test can observe
a stale CSV when the capture record publishes its end time first. The writer now replaces
the tracking CSV and writes the companion files before publishing the capture record.
A blocked CSV write leaves the previous capture record visible. The worker's final write
still includes the queued frame.
[Snapshot write](../../apps/scancraft/src/capture.rs#L403) ·
[CSV publication regression](../../apps/scancraft/src/app.rs#L16912)

On Linux, the eight Camera View tests at `20ef623` reproduced both footprint failures.
The CSV-publication regression failed when run against `d09628b`. The final focused run
passed all 11 tests, including both footprint assertions, the chart and caption checks,
and the CSV-publication regression.

With the default test concurrency, both original footprint tests and the queued-frame stop test
passed. Two simulator tests timed out waiting for tracked frames after their streams ended:
`discarding_or_restoring_a_frame_takes_back_the_object_accepted_for_the_whole_pass` and
`review_unswitched_auto_continues_as_handheld`.
The same two tests passed with `--test-threads=2`, while four other simulator captures timed
out with the same status. The app spawns preview stop and capture start as separate tasks
that compete for the device mutex. If start acquires it first, the simulator's `stop_preview`
can clear the active capture flag. This is a plausible cause of the stream endings.
[Preview stop](../../apps/scancraft/src/app.rs#L1817) ·
[Capture start](../../apps/scancraft/src/app.rs#L2359) ·
[Simulator stop](../../crates/scancraft-driver/src/mock.rs#L1549)

```sh
cargo test --release --no-fail-fast -p scancraft --bin scancraft -- --skip discovery
```

```text
test result: FAILED. 631 passed; 2 failed; 27 ignored; 0 measured; 2 filtered out; finished in 255.66s
```

With `--test-threads=2` appended after `--skip discovery`:

```text
test result: FAILED. 629 passed; 4 failed; 27 ignored; 0 measured; 2 filtered out; finished in 518.02s
```

## Live test 2026-12-15

Owner's handheld POP 4 USB test of `dev-2026-12-15a` (`dd0e063`, Hybrid HD + Color, General preset,
200–600 mm) showed three tracking defects when registration collapsed mid-pass (normal frames:
1,000–2,300 inliers, median ~1,900, RMSE 0.25–0.4 mm): collapsing frames stayed `tracking` and
stored keyframes down to 0–56 inliers, a 73-inlier relocalisation 474 mm away was confirmed at 75
inliers and fused as keyframe 135, and no pose-jump safety net blocked sudden jumps.

### Triage of interrupted commit `2746eb3`

| Item | Status on `2746eb3` | Follow-up done on this branch |
| --- | --- | --- |
| `new_points` one-row-late attribution | Done (`FuseJob.frame`, `Fusion::frame_counts`, `put_frame_fusion`, end-of-session flush) | Switched `put_frame_fusion` to a reverse segment scan (matching `put_late_keyframes`) and cleared `row.new_points` / `merged_frames` on Auto-turntable rollback. |
| Defect 1 — support floor (relative + absolute, all modes) | Partly done (`minimum_support`, `skip_frame_as_lost` below `MIN_ALIGN_SURFELS`, geometric gating of strong colour hints) | Fixed three regressions: removed `None -> skip_frame_as_lost` on missing geometry (restoring `no_geometry`); added `Tracker::reset_support_history` when switching from whole-scene to object mask or when a late turntable crop starts; excluded `DotsPose` (`pose_required()`) from outer `colour_pose` so Cross Lines + Color keeps using inner-validated fixed poses. |
| Defect 2 — relocalisation support, visibility, colour consistency, confirmation, no tentative fusion | Partly done (`relock_ratio`, `relock_conflict`, `registration_limit`, `colour_consistent`, `confirms`) | Allowed large-step recovery fits while `Lost` (with `dt > 200 ms`) that pass all Rule-2 gates to enter tentative relocalisation instead of discarding them, and used `iterations` (2× in `recovery_only`) in relocalisation — fixing `feature_tracking_recovers_from_a_lost_stretch_with_depth_present`. |
| Defect 3 — pose-jump safety net (> 60 mm or > 25° within 200 ms) | Partly done (`quick_jump` + `large_pose_step`) | Stopped direct ICP fallback to `current_pose` when a prior/fixed colour hint already confirmed a `quick_jump` geometrically (preventing ICP from landing in a false local minimum near the old pose). |
| Tests (a), (b), (c) failing on `dd0e063` | Partly done (3 `PointCloud` unit tests in `scancraft-slam`, no 640×512 simulator scenes or Color-pipeline coverage) | Added 6 simulator-scene tests in `crates/scancraft-pipeline/tests/tracking_gates.rs` (Feature and Color) and verified all 6 fail on `dd0e063` (`0 passed; 6 failed`). |
| `SCANCRAFT_TRACKING_PASS` `#[ignore]` replay audit | Done (`recorded_tracking_respects_registration_gates`) | Verified skip when unset and passing runs against all three `usb-pop4-v1` passes. |
| Report section & Color-tracking explanation | Missing | Added below. |

### Causes and fixes

- **`new_points` attribution (confirmed one row late on `dd0e063`):** `Tracker::store_frame`
  submits each `FuseJob` to a background thread (`crates/scancraft-slam/src/fusion.rs`). Previously,
  `worker.rs` and `replay.rs` drained `tracker.take_new_points()` immediately after
  `pipeline.process`, so a frame's newly visible points landed on whichever row ran after the
  background merge finished — typically the next row. In the live log, `1070308 lost rel 1 ... new 598`
  did not fuse a tentative or lost frame: those 598 points belonged to frame `1070214` (keyframe 135,
  logged as `new 0`), just as `1069978 lost ... new 96` belonged to `1069931` (kf 134) and
  `1069884 inl 0 ... new 122` belonged to `1069837` (kf 133). `FuseJob` now tags each merge with its
  originating frame index, and `capture::put_frame_fusion` credits completed merges (and end-of-session
  flushes) directly to that frame's row.
  [Fusion job](../../crates/scancraft-slam/src/fusion.rs#L18) ·
  [Row attribution](../../apps/scancraft/src/capture.rs#L457)
- **Rule 1 — registration support across modes:** `TrackingStatus::inliers` counts 2.5 mm
  registration-voxel surfels within the final 2.0 mm ICP gate (`point_to_plane::align`); Color
  tracking's ORB features do not add to `inliers` (they only decide whether `ColorPoseEstimator`
  emits a `Prior` or `Fixed` hint). Previously, strong colour hints (`HintKind::Fixed`, ≥ 100 RGB
  inliers and ≤ 1.8 px RMS) jumped straight to `apply_fixed_pose` without geometric registration,
  and frames below `MIN_ALIGN_SURFELS` (50) returned `Tracking` at the previous pose (`1069884`
  with 0 inliers). Now `Tracker::minimum_support` enforces `max(absolute, relative)` — `300` for
  640×512 depth images (scaled proportionally for smaller depth maps, floor `50`), and `35%` of the
  median inliers over the last 20 accepted frames once 8 frames are recorded (so a ~1,900-inlier pass
  requires ≥ 665 inliers, rejecting the entire `564 -> 298 -> 123 -> 76 -> 0 -> 56` collapse). Strong
  colour hints are scored at 0 iterations against the geometric model and must pass the same support,
  ratio, RMSE, visibility conflict and motion gates before acceptance (falling back to ICP if the
  colour pose fails). Marker-fixed and outer `DotsPose` laser-line passes keep their own fixed-pose
  gates while `DotsPose`'s inner dot+colour tracker applies the full Rule 1–3 gates. Switching from
  whole-scene tracking to an AI object mask or activating a late turntable crop resets the rolling
  history while keeping the absolute floor active.
  [Minimum support](../../crates/scancraft-slam/src/lib.rs#L822) ·
  [Registration loop](../../crates/scancraft-slam/src/lib.rs#L1392)
- **Rule 2 — relocalisation and confirmation:** Relocalisation and its confirming frame both require
  `inliers >= registration_limit`, `inlier_ratio >= max(relocalize_min_inlier_ratio, min_inlier_ratio)`
  (0.50), `rmse_mm <= max_rmse_mm` (1.0 mm), `visibility_conflict <= min(relocalize_max_visibility_conflict, max_visibility_conflict)`
  (0.08), and — in Color tracking — agreement with any usable RGB pose estimate (`colour_consistent`,
  within 25 mm / 0.15 rad; when no recent colour keyframe matches after a long loss, geometric
  recovery still proceeds). Tentative relocalisations return `Lost` with `relocalized = true` and
  never store keyframes or fuse; confirmation requires the next frame to pass the same gates within
  one frame step of the tentative pose. This rejects 73/75-inlier distant relocalisations while still
  accepting a genuine re-lock such as `1076248` (1,663 inliers) → `1076342` (1,599 inliers).
  [Relocalisation](../../crates/scancraft-slam/src/lib.rs#L1428) ·
  [Colour check](../../crates/scancraft-slam/src/lib.rs#L859)
- **Rule 3 — pose-jump safety net:** Any direct pose step exceeding `60 mm` or `25°` within `200 ms`
  of the last accepted frame (`quick_jump`) is refused from direct acceptance and cannot fuse on its
  first frame; when a prior or fixed colour hint already matches geometry across that jump, the
  tracker skips `current_pose` ICP fallback (avoiding a false local minimum near the old pose) and
  requires Rule-2 relocalisation + confirmation. Large steps while `Lost` likewise require tentative
  relocalisation and next-frame confirmation before any fusion.
  [Pose-jump guard](../../crates/scancraft-slam/src/lib.rs#L480) ·
  [Direct/relock hand-off](../../crates/scancraft-slam/src/lib.rs#L1411)

### Colour features vs geometry when the part moves on a static table

In `scancraft-color`, `ColorTracker` converts the RGB image to BT.601 luma greyscale (`to_gray`,
downsampled 2×) and detects up to 1,200 FAST-9/Harris/BRIEF corners uniformly across a 32 px grid
(`crates/scancraft-color/src/features.rs`, `tracker.rs`): it responds to luminance contrast anywhere
depth exists, not chroma or colour saturation, so a colourful part is not weighted above a textured
or high-contrast monochrome table/background. It matches against the last 3 keyframes with 3D–3D
RANSAC (4 mm) and Huber-weighted PnP (4 px), which locks onto whichever rigid group (the moved part
or the static table/background) supplies more matched corners with depth. `ColorPoseEstimator`
(`crates/scancraft-pipeline/src/color.rs`) then hands estimates with `< 100` inliers or `> 1.8 px`
RMS as a `HintKind::Prior` (only an initial guess; point-to-plane ICP over all depth surfels decides
the pose) and estimates with `>= 100` inliers and `<= 1.8 px` RMS as `HintKind::Fixed` (now scored
directly against the geometric model before falling back to ICP). Consequently, on an uncropped
handheld scan where the part moves slightly on a static table, a weak colour estimate is pulled back
by ICP over the whole depth frame (dominated by whichever surface has more geometric area and normal
constraints, or an average between them), and even a strong colour estimate that follows the moved
part is rejected and handed to ICP (or marked Lost) if the static table's geometric mismatch breaks
RMSE, inlier ratio, or visibility conflict; reliable part-following requires cropping out the table
(Turntable mode or Live AI mask on Object basis).

### Verification

Baseline check on `dd0e063` with only the new simulator test file `tracking_gates.rs` copied over:
all 6 simulator tests reproduced the faults (`test result: FAILED. 0 passed; 6 failed`).

```sh
SCANCRAFT_TRACKING_PASS=/path/to/pass-N \
cargo test --release --no-fail-fast -p scancraft recorded_tracking_respects_registration_gates -- --ignored --nocapture --skip discovery
```

| Suite / check | Release summary |
| --- | --- |
| `scancraft-color` | `test result: ok. 9 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.87s` |
| `scancraft-driver` | `test result: ok. 61 passed; 0 failed; 0 ignored; 0 measured; 1 filtered out; finished in 7.18s` |
| `scancraft-driver-revopoint` | `test result: ok. 171 passed; 0 failed; 2 ignored; 0 measured; 1 filtered out; finished in 61.24s` |
| `scancraft-pipeline` (lib) | `test result: ok. 84 passed; 0 failed; 2 ignored; 0 measured; 0 filtered out; finished in 3.43s` |
| `scancraft-pipeline` (`global_marker_map`, `laser_metro_prepared`, `laser_pose_led`, `parallel_frames`) | `8 passed; 0 failed; 1 ignored` |
| `scancraft-pipeline` (`mock_turntable`) | `test result: ok. 16 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 52.58s` |
| `scancraft-pipeline` (`tracking_gates`) | `test result: ok. 6 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 10.01s` |
| `scancraft-pipeline` (`turntable_table_markers`) | `test result: ok. 10 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 21.15s` |
| `scancraft-pipeline` (`dots_color_repro --ignored`) | `test result: ok. 2 passed; 0 failed; 0 ignored; 0 measured; 84 filtered out; finished in 37.66s` |
| `scancraft-slam` | `test result: ok. 72 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 6.74s` |
| `scancraft` (`replay -- --skip discovery --test-threads=1`) | `test result: ok. 14 passed; 0 failed; 6 ignored; 0 measured; 643 filtered out; finished in 140.89s` |
| `recorded_tracking_respects_registration_gates` (unset) | Skipped cleanly (`ok. 1 passed; 0 failed`) |
| `recorded_tracking_respects_registration_gates` (`usb-pop4-v1/vcsel-feature/pass-2`) | `20 accepted, 0 refused, 1 fused frames, 3110 total points` (`ok`) |
| `recorded_tracking_respects_registration_gates` (`usb-pop4-v1/cross-marker/pass-2`) | `119 accepted, 1 refused, 119 fused frames, 8062 total points` (`ok`) |
| `recorded_tracking_respects_registration_gates` (`usb-pop4-v1/single-marker/pass-2`) | `116 accepted, 1 refused, 116 fused frames, 2044 total points` (`ok`) |

`cargo clippy --release -p scancraft -p scancraft-pipeline -p scancraft-slam --no-deps` exited
cleanly with only pre-existing warnings, and `git diff --check` passed. Note: when running the app
`replay` suite with default parallel test threads, `a_continued_pass_replays_each_session_with_its_own_settings_and_skips_unrecorded_ones`
once hit the pre-existing `stop_preview`/`start_scan` race noted above; it passed in isolation and
in the full `--test-threads=1` replay run. The owner's private Hybrid HD + Color pass remains to be
checked on the owner's PC with `SCANCRAFT_TRACKING_PASS`.

## Review of the tracking gates

Two reviewers and an adversarial verifier checked `c97e34f`; every item below was fixed on top of
it, each with a test that fails on `c97e34f` (verified in a scratch worktree of `c97e34f` with the
new tests copied over: 13 of 14 new `scancraft-slam` tests fail there — the 14th,
`a_colour_pose_with_clearly_more_support_than_anything_else_may_relock`, is the positive control
that must keep passing — and the new `scancraft-pipeline` tests `a_locating_tracker_is_placed_by_the_first_marker_pose_with_deferred_depth`
and `feature_small_masked_part_starts_the_model_and_tracks` fail there too). The protection the
owner needs is unchanged: the live case (inliers 564 → 298 → 123 → 76 → 0 → 56, then a 73-inlier
relocalisation 474 mm away) stays refused — a full depth image keeps the absolute floor of 300, so the
collapsing frames (≤ 298 inliers) and the 73-inlier relocalisation fail it whatever the relative limit does — and a genuine re-lock (the 1663-inlier one) stays accepted
(`*_sparse_distant_relocation_refused_and_genuine_relock_accepted`, six `tracking_gates` tests, all
still pass).

| # | Item | Held? | Fix | Test |
| --- | --- | --- | --- | --- |
| 1 | Locating never ends with deferred marker depth | Held | `crates/scancraft-pipeline/src/lib.rs:1164` and `:1183`: the early return on `Lost` is taken only when the tracker was not locating before the call (the locating no-op is not a refusal); the frame waits in `pending` and the next marker pose ends locating (`Tracker::register`). | `depth_timing::tests::a_locating_tracker_is_placed_by_the_first_marker_pose_with_deferred_depth` (Full-field Marker, `DepthTiming::pop4_usb`, `begin_locating`, then marker poses: locating ends, keyframes appear) |
| 2 | Absolute floor on cropped / masked depth | Held | `crates/scancraft-slam/src/lib.rs:865` `minimum_support`: 300 × the share of valid depth pixels, clamped to `[MIN_ALIGN_SURFELS, 300]`; the relative rule is kept. A full frame still asks 300 (the live collapse case: a full depth image, 56–123 inliers, stays refused). | `tests::a_small_part_in_a_masked_depth_map_starts_the_model_and_is_tracked` (a ~30 mm patch of 51–299 registration surfels in a 60 × 60 px valid patch of a 640 × 512 map: starts and tracks six frames), `tracking_gates::feature_small_masked_part_starts_the_model_and_tracks` (MockDevice 72 × 72 px patch: starts, 10 frames tracked, keyframes stored, limit < 300) |
| 3 | The relative limit never recovers | Held (the expiry itself changed in fix round 2 below) | `lib.rs:889` `relative_limit_expired` (lost ≥ 12 frames, or ≥ 2000 ms of device time since the last accepted frame, which also covers a pause); `lib.rs:761` `begin_locating` and `:705` `seed_model` clear `support_history`; `:897` `record_acceptance` restarts the baseline when the limit had expired; `apps/scancraft/src/worker.rs:895` / `:1307` `basis_changed` resets it on every change of what is registered (cut depth ↔ whole depth, from `None` too, held frames change nothing), the replay does the same (`replay.rs:614`). | `tests::the_relative_support_limit_expires_while_lost`, `…_by_device_time_too`, `after_a_pause_a_smaller_view_starts_a_new_support_baseline`, `locating_and_seeding_start_the_support_history_afresh`, `worker::tests::the_support_baseline_restarts_on_every_change_of_what_is_registered` |
| 4 | Pose-jump guard | Held | `lib.rs:1499` ff.: a geometrically good guess that jumps is remembered (`jump_fit`), the remaining guesses are still tried and the first non-jumping good fit is taken. A near fit that is clearly worse than the jump's fit (< 90 % of its inliers or rougher than 2 × its RMSE + 0.1 mm — a partial minimum the frame slid into) is not accepted: the jump goes to re-location and confirmation as before (`lib.rs:926` `comparable_to_jump`). Without a good alternative nothing changed. `lib.rs:498` `quick_step_limits`: 60 mm / 25° up to 200 ms, proportional to the elapsed device time up to `STALE_POSE_MS` = 1000 ms, no limit beyond (a stale pose is no evidence; markers refused for ever otherwise); `lib.rs:817` `set_frame_context` drops the last pose when the device clock goes back. | `tests::a_wrong_far_hint_does_not_stop_the_other_starts_from_tracking_the_frame` (periodic scene, hint one period behind), `a_jump_after_a_long_gap_is_still_caught_by_the_speed_limit` (156 mm in 400 ms refused, 100 mm in 400 ms tracked, stale gap and clock reset tracked), `the_step_limits_grow_with_the_elapsed_device_time`; the Color simulator jump test `fast_pose_jump_is_refused_on_its_first_frame_in_simulator` would have failed with a plain "continue" (the current-pose fit slid to a 5598-inlier partial minimum 24 mm from the real pose) and now passes through the comparison |
| 5 | Colour consistency | Held | `lib.rs:932` `colour_consistent` vetoes only a `Fixed` colour pose, never a `Prior`; colour-started fits (the fit scored at the colour pose and the ICP started from it) can no longer confirm or re-lock on their own agreement with the hint: they are collected as `colour_candidates` and accepted only with ≥ 2 × the support limit and ≥ 1.5 × the best fit from a start without colour that passed the geometry but disagreed (`lib.rs:942` `colour_alone_accepted`, loop `:1497`–`:1610`). A fit from a non-colour start that agrees is accepted directly as before. The seeded start does not count a colour hint as an independent start. | `tests::a_weak_colour_prior_does_not_block_a_clear_geometric_relock`, `a_colour_pose_cannot_relock_on_its_own_agreement_with_itself` (flat model, wrong colour pose), `a_colour_pose_with_clearly_more_support_than_anything_else_may_relock` (control); `tracking_gates::color_relocation_is_refused_when_rgb_pose_contradicts_geometry` still passes |
| 6 | Floor scales with the pixel count | Held | Folded into 2: the share of valid pixels, not the count, capped at 300. | `tests::the_absolute_support_floor_follows_the_valid_depth_share_not_the_pixel_count` (1280 × 1024 full: 300, not 1200) |
| 7 | Sparse frame while locating restarts the two-frame lock | Held | `lib.rs:1336` `refuse_sparse_frame` and the sparse path use `lost_while_locating` again; `reject_registration` (`:1317`) no longer clears `locate_candidate` / `locate_origin`. | `tests::a_sparse_frame_while_locating_keeps_the_candidate_waiting_for_confirmation` |
| 8 | An abandoned seed reports Lost | Held | `lib.rs:1336`: a seed given up on a sparse frame leaves the tracker `Idle` with no model and no lost frame counted. | `tests::a_seed_given_up_on_a_sparse_frame_leaves_the_tracker_idle_not_lost` |
| 9 | The replay audit trusts the tracker's own limits | Held | `apps/scancraft/src/replay.rs:1292` `recorded_tracking_respects_registration_gates`: optional expectations (`SCANCRAFT_TRACKING_EXPECT` = file, else `tracking_expect.txt` in the pass folder; lines `<device_ms> not_fused` / `<device_ms> accepted`, `#` comments; a time no replayed frame has is an error) and a fixed ceiling between any two fused frames (`fused_step_ceiling`; 80 mm / 30° per started 100 ms here, replaced in fix round 2 below), both independent of `registration_limit()` and the jump constants. | `replay::expectation_tests::*` (parser, a fused / refused / tentative / unknown frame is caught, the ceiling) |

The owner's run on the recording (no recording here, so not run in this job):

```sh
printf '1070214 not_fused\n1070308 not_fused\n1076248 accepted\n' > /tmp/expect.txt
SCANCRAFT_TRACKING_PASS=/path/to/pass-N SCANCRAFT_TRACKING_EXPECT=/tmp/expect.txt \
cargo test --release -p scancraft --bin scancraft recorded_tracking_respects_registration_gates -- --ignored --nocapture --skip discovery
```

Notes: the relative limit's expiry (12 frames / 2 s) and the stale limit (1 s) are new constants
(`RELATIVE_LIMIT_EXPIRY_*`, `STALE_POSE_MS`); a marker pose that jumps further than the scaled limit
is now refused for up to 1 s of device time instead of being taken after 200 ms. The earlier
"Rule 1" text above (absolute 300 scaled by the pixel count) and "Rule 3" (a fixed 200 ms window)
are superseded by this section.

### Verification of the fix round

Old behaviour: the new tests copied onto `c97e34f` in a scratch worktree (`scancraft-slam` lib:
`73 passed; 13 failed`, only the positive control passes of the 14 new tests; `scancraft-pipeline`
lib `84 passed; 1 failed` (the locating test) and `tracking_gates` `6 passed; 1 failed` (the small
masked part)).

New behaviour, on this branch (release):

```
cargo test --release --no-fail-fast -p scancraft-slam -p scancraft-pipeline -p scancraft-color -p scancraft-driver -- --skip discovery
  scancraft-color            test result: ok. 9 passed; 0 failed; 0 ignored
  scancraft-driver           test result: ok. 61 passed; 0 failed; 0 ignored; 1 filtered out
  scancraft-pipeline (lib)   test result: ok. 85 passed; 0 failed; 2 ignored
  global_marker_map          test result: ok. 2 passed; 0 failed; 1 ignored
  laser_metro_prepared       test result: ok. 2 passed; 0 failed; 0 ignored
  laser_pose_led             test result: ok. 3 passed; 0 failed; 0 ignored
  mock_turntable             test result: ok. 16 passed; 0 failed; 0 ignored
  parallel_frames            test result: ok. 1 passed; 0 failed; 0 ignored
  tracking_gates             test result: ok. 7 passed; 0 failed; 0 ignored
  turntable_table_markers    test result: ok. 10 passed; 0 failed; 0 ignored
  scancraft-slam (lib)       test result: ok. 86 passed; 0 failed; 0 ignored
cargo test --release --no-fail-fast -p scancraft --bin scancraft -- --skip discovery
  test result: FAILED. 636 passed; 1 failed; 28 ignored; 0 measured; 2 filtered out; finished in 258.49s
```

The one failure, `app::tests::review_unswitched_auto_continues_as_handheld` ("timed out waiting
for frames to be tracked: Capture ended: the scanner stopped sending frames"), is a load timeout of
the simulator capture (it had been running for over 60 s next to the other app tests); rerun alone
it passes (`1 passed; 0 failed`, 3.28 s). The ignored recorded-tracking audit was not run here (no
recording in this sandbox).

## Review of the fix round (second review, `a20b84a`)

A further review of `a20b84a` found one high and two medium problems in the colour / jump logic of
`Tracker::register` (`crates/scancraft-slam/src/lib.rs`); all three held and are fixed. The low
findings (L1 a pending seed with fewer than `MIN_ALIGN_SURFELS` surfels is never abandoned, L2 the
first deferred marker frame while locating has no jump reference, L3 the replay audit's fused-step
ceiling grows with every pause and its expectations match `device_ms` across segments) were not
touched.

| # | Finding | Fix | Tests (fail on `a20b84a`) |
| --- | --- | --- | --- |
| H1 | A colour-only re-location was judged against an unmeasured independent fit on every lost frame but each third, and was then confirmed by a fit from its own pose | (a) `relocate_now` is also true whenever a colour candidate exists, so the starts without colour are always measured first. (b) `unconfirmed_by_colour` remembers that the pending re-location rests on the colour alone; while it is set, starts derived from its pose (the fit from the pose, IMU / velocity steps) only join the colour candidates (same bar: ≥ 2 × limit and ≥ 1.5 × the best independent fit), and the stored-keyframe starts run on the confirming frame too: one that lands where the re-location is confirms it, one that lands elsewhere counts as independent support against it. | `a_colour_pose_is_judged_against_independent_starts_on_every_lost_frame` (1 to 6 lost frames, wrong Fixed pose, also the following frame fuses nothing), `a_colour_only_relocation_is_not_confirmed_by_a_fit_from_its_own_pose` |
| M1 | A near fit ≥ 90 % as good as a *strong* (Fixed colour) jump was accepted and fused on ambiguous geometry | `jump_fit` records whether the jump started at the strong colour pose; next to such a jump a near fit never decides directly (the comparable shortcut stays for a weak Prior / no hint), the jump goes to re-location. | `a_near_fit_does_not_overrule_a_strong_colour_jump_on_ambiguous_geometry` (a plane model, last pose in the middle, Fixed pose 64 mm back: nothing fused, not Tracking); control `a_near_fit_as_good_as_a_weak_prior_jump_still_tracks` (periodic scene) passes before and after |
| M2 | `break` on a non-comparable near fit ended the starts and left it out of `independent_best` | The fit is set aside with `continue`: the remaining starts are still tried, and it counts in `independent_best` (not when it started at the colour pose). | `a_near_fit_that_was_set_aside_still_counts_against_a_colour_only_candidate` (no stored start, nothing else measured: the colour pose that fits no better than the near fit is not taken). The "later start would have been accepted" half could not be built: on every simulated scene the velocity and current-pose starts converge to the same fit, so it has no test of its own. |

Verification (release, `--no-fail-fast`): old behaviour: the four new tests copied onto `a20b84a`
in a scratch worktree, 4 failed, the two controls pass. New behaviour: `scancraft-slam` lib 91
passed (86 + 5 new), `scancraft-pipeline` lib 85, `tracking_gates` 7, `turntable_table_markers` 10,
`mock_turntable` 16, `scancraft-color` 9, `scancraft-driver` 61, all other targets ok;
`scancraft --bin scancraft`: 634 passed, 3 failed under load
(`the_live_ai_mask_card_is_open_with_the_models_installed_and_offers_reset_and_the_gestures`,
`a_new_pass_hides_the_earlier_ones_but_continuing_does_not`,
`a_pass_recorded_but_never_saved_keeps_its_id_and_its_recording_after_a_crash`, each
`app.rs` simulator / UI waits), all three pass when rerun alone (2.8 s). The live case (collapse
inliers ≤ 298, the 73-inlier far re-location refused, the 1663-inlier re-lock accepted) is covered by
the unchanged `tracking_gates` tests. Not run: the ignored recorded-tracking audit (no recording).

## Fix round 2 (2026-12-16): the support protections weakened at once

An independent check found that after round 1 a long lost streak lowered both support protections
together: the absolute floor scales with the valid depth share (down to 50) and the relative 35 %
limit expired after 12 lost frames, so with 12 or more lost / sparse frames first the 73-inlier
distant re-location of the live failure was accepted (and fused) again. Round 1's
`*_sparse_distant_relocation_refused_and_genuine_relock_accepted` passed only because it loses just
3 frames. Reproduced here (new tests below, all fail on `900624d`): a sparse view of an earlier pose
after 12 lost frames was not even a re-location, it was taken as `Tracking` at the *last* pose
(169 registration inliers, the central patch of the object fits the model wherever the tracker
thinks it is) and fused as a keyframe.

### 1. Support after a long lost streak (`crates/scancraft-slam/src/lib.rs`)

Three rules, chosen so that "no 300 floor on masked depth" and "recovery after a real change of view"
both keep working:

| Rule | Where | What |
| --- | --- | --- |
| Far re-locations keep the pre-loss reference | `support_reference` (field), `reference_limit` `:906`, `SUPPORT_REFERENCE_SHARE` `:513`, loop `:1677`, re-location block `:1717` | The median of the last settled baseline (history >= 8 frames) is kept while the history restarts after an expiry. A re-location (a `large_lost_step` fit, or a keyframe start) whose pose is farther than the speed limit from the last accepted pose needs 35 % of it, however long the tracker was lost. Below that it is refused outright (not even tentative): such a frame can show a degenerate view as well as a real, smaller one, and a wrong far pose must never be fused. Replaced by the new baseline once that has 8 frames; cleared with the history by `clear_support` (`seed_model`, `begin_locating`, `rebuild`, `start_world`, `reset_support_history` = every mask-basis change). |
| The relative limit is lowered, not dropped | `relative_limit_state` `:965`, `LAPSED_LIMIT_SHARE` `:504`, `LAPSED_LIMIT_FRAMES` / `_MS` `:508-509`, `minimum_support` `:929` | After 12 lost frames or 2 s the limit is 15 % of the median (was: 0, so only the floor of 50). Only after 150 lost frames or 10 s without an accepted frame (a long pause, the scanner carried away) is it dropped. The live frames had 56-123 inliers against a baseline of ~564-1700 (3-22 %); a real closer view keeps clearly more (first round's ~23 % case still recovers). |
| A colour re-location is taken on the cadence | `relocate_now` `:1694`, `relocation_ran` `:1700` | Round 1 made the full re-location run on every lost frame whenever a Fixed colour fit passed the gates. Now the colour candidate is only judged on the frames where the independent starts ran (every third lost frame, as for any re-location; the confirmation of a colour-only re-location still forces them on its one frame). |

Why not "tentative, confirmed by the next frame": the two sparse frames of the test (consecutive
views of one place) agree with each other, so a confirmation by agreement would fuse them; a held
sparse view of one place is exactly the failure. Ways back from a view with less than the share:
the view near where the scanner was lost (15 % rule, then floor), more of the scene in view, a new
session / seed / mask basis, or 10 s without an accepted frame.

Tests (all fail on `900624d`, except the two controls):
`a_sparse_far_relocation_is_refused_however_long_the_tracker_was_lost` (3, 12, 30, 60 lost frames:
refused, nothing fused, no keyframe), `a_sparse_view_near_the_last_pose_needs_the_lowered_share_until_the_loss_is_very_long`
(12/30/60: sliver refused, closer view taken; 150 frames: sliver taken),
`the_far_reference_follows_a_real_change_of_view` (new baseline, then a far re-location of that
size is taken; `begin_locating` / `reset_support_history` forget the reference),
`the_relative_support_limit_expires_by_device_time_too` (adapted: 15 % at 2 s, floor at 10 s);
controls: `a_full_far_relocation_is_accepted_after_a_long_lost_streak` (12/30/60, genuine re-lock
accepted and confirmed), the first round's masked-part tests. Pipeline (simulator,
`crates/scancraft-pipeline/tests/tracking_gates.rs`):
`feature_sparse_distant_relocation_is_refused_after_long_lost_streaks` (12 and 60 lost wall frames)
and `color_..._after_long_lost_streaks` (30): the same orbit, sparse distant views and genuine
return as before, parametrised by the lost streak.

### 2. Replay audit (`apps/scancraft/src/replay.rs`)

* `fused_step_ceiling` (`:1313`) is a speed: 20 mm / 10 deg plus 400 mm/s / 200 deg/s of the device time
  between two fused frames, the time credited up to 1 s. The 474 mm step 600 ms after the last
  fused frame (ceiling 260 mm) is caught; the old ceiling (80 mm per started 100 ms = 480 mm) passed
  it. After a gap longer than 1 s (`fused_step_problem` `:1323`) a step beyond the 1 s ceiling needs
  a confirmed re-location since the last fused frame. The audit loop is `audit_tracking` (`:1356`,
  returns the problems, so it can be tested).
* Expectations name the segment: `<segment>:<device_ms> not_fused|accepted` (`FrameKey` `:1234`); a bare
  `<device_ms>` that frames of more than one segment have is an error ("name it as ..."), not
  matched against whichever segment.
* Synthetic check, `simulator_sweeps_stay_inside_the_fused_step_ceiling` (handheld orbits through the
  real pipeline and tracker, 24 frames fused each): the largest step is 10 % (0.015 rad / 50 ms),
  26 % (0.04 rad / 50 ms, about 2.5 times the default speed) and 13 % (0.025 rad / 80 ms) of its ceiling;
  a 300 mm/s sweep with a frame every 80 ms passes in a unit test.
* Tests: `a_474_mm_step_600_ms_after_the_last_fused_frame_is_caught`,
  `after_a_long_gap_only_a_confirmed_relocation_may_move_the_fused_pose`,
  `the_fused_step_ceiling_is_a_speed_with_a_capped_credit`,
  `an_expectation_is_matched_in_its_own_segment_and_a_shared_device_time_must_name_one`.

### 3. L1 and L2

* **L1** `lib.rs:1499`: a frame below `MIN_ALIGN_SURFELS` while locating goes through
  `refuse_sparse_frame`, so a pending seed counts it as an attempt and is given up (`Idle`, no model).
  Test `a_seed_is_given_up_on_frames_below_the_alignment_minimum_too` (fails on `900624d`).
* **L2** `lib.rs:1466` `locate_fixed`, `fixed_pose_agrees` `:1010`: while locating, the first marker (fixed)
  pose places nothing (the frame stays `Lost`, locating, nothing fused); the next pose within the speed
  limit of it (for the device time between them) ends locating. No device clock (the
  seeded laser test, `set_frame_context` never called) locks at once as before. Test
  `locating_with_marker_poses_needs_two_that_agree` (a wild first pose at 700 mm, then the real pose,
  then a pose that agrees with it) fails on `900624d`. Cost: one marker frame (its depth, in the
  deferred-depth path) is not fused when a pass starts locating.

### 4. Marker jump guard

`apply_fixed_pose` (`lib.rs:1828`, `refused_fixed_jump`): a marker pose that jumps beyond the speed limit
is still refused, but the next marker pose that agrees with it (within the speed limit for the time
between the two) is taken. A real fast move, or a bad accepted pose that the markers then correct,
now costs one frame instead of up to `STALE_POSE_MS` (1 s) of Lost, unfused frames. The window is
the markers' own agreement (the marker tracker only hands over `Fixed` poses that passed its rms and
inlier gates), not a time. Tests: `markers_that_agree_with_each_other_end_a_jump_refusal_after_one_frame`
(100 mm in 50 ms refused, the next pose taken; fails on `900624d`),
`a_lone_wrong_marker_pose_is_refused_and_two_that_disagree_do_not_agree` (control: guard stays).

### 5. Re-location cost

Measured on a flat 300 x 110 mm model (1900 surfels a frame, 40 keyframes, 6 usable for re-location),
30 lost frames in Color mode, each with a strong colour pose that passes the gates and an independent start
that disagrees (so the frame stays lost), `Tracker::register_with` per frame, release build:

| | mean | frames without / with re-location |
| --- | --- | --- |
| before (`900624d`, re-location on every such frame) | 211 ms | all ~200 ms |
| after (cadence) | 87 ms | 46-50 ms / 160-175 ms every third |

Test `a_strong_colour_pose_is_taken_only_on_the_relocation_cadence` (3..8 lost frames: re-located
only when `lost % 3 == 0`; fails on `900624d`).

### Verification

```
cargo test --release --no-fail-fast -p scancraft-slam -p scancraft-pipeline -p scancraft-color -p scancraft-driver -- --skip discovery
  scancraft-slam (lib)       test result: ok. 100 passed; 0 failed        (was 91)
  scancraft-pipeline (lib)   test result: ok. 85 passed; 0 failed; 2 ignored
  tracking_gates             test result: ok. 9 passed; 0 failed          (was 7; 139 s)
  turntable_table_markers    test result: ok. 10 passed; mock_turntable ok. 16 passed; global_marker_map ok. 2 passed
  scancraft-color 9, scancraft-driver 61: ok
cargo test --release --no-fail-fast -p scancraft --bin scancraft -- --skip discovery
  test result: FAILED. 638 passed; 3 failed; 28 ignored   (3 simulator capture timeouts, see below)
cargo test --release -p scancraft --bin scancraft -- expectation_tests
  test result: ok. 7 passed
```

The 3 app failures are `pump` timeouts of the simulator capture (`timed out waiting for frames to be
tracked: Capture ended: the scanner stopped sending frames`); a different set of three fails on each
full run (before this round: 3, 1 and 3 failures, also with `--test-threads=4`), and each passes
alone. `a_pass_recorded_but_never_saved_keeps_its_id_and_its_recording_after_a_crash` failed once in
three single runs, then passed 18 of 18 on this head; the base commit `900624d` passed 8 of 8. Not
shown to be caused by this round, not fixed either.
