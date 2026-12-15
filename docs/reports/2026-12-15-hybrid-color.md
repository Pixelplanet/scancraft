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
