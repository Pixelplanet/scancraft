# Hybrid HD capture and turntable support, 2026-12-15

The POP 4 owner's USB recording showed the box at 210–260 mm. With a 150–600 mm replay window,
88% of the first frames' points fell in 200–260 mm and most of the rest were background at
440–480 mm. ScanCraft's 250 mm near limit left 2–13 k fused points in the turntable passes,
compared with 400–750 k handheld. The device recommended 150–400 mm. Revo Scan 6's SDK log of
2026-12-15 showed `0x707 200 600` on every Hybrid HD start. Recordings and SDK logs remain private.

## Turntable support

Feature and Color turntable passes pool their initial depth frames as before. Region estimation
requires an up-facing plane with enough inliers, object points near the plane, and a nearby
two-dimensional patch of that plane. Intersections across separated surfaces can look horizontal
in RANSAC and still fail the support check. Without confident support, the filter logs that it is
capturing without a crop and forwards the unmodified cloud and depth after initialization, retaining
the depth-window points for tracking and fusion. The fallback stays in effect for the pass.
Marker and Global Marker retain their existing region and marker-assisted acquisition logic.
[Pipeline selection](../../crates/scancraft-pipeline/src/lib.rs#L1388) ·
[Region estimation](../../crates/scancraft-pipeline/src/turntable.rs#L1412) ·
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
| Full-field HD + Marker / Global Marker with RGB texture | Explicit off | Same fill sequence when RGB is supported |
| VCSEL Rapid + Color | Explicit off | Same fill sequence |
| Cross Lines + Color (lines and dots) | No enable | Same fill sequence |
| Cross Lines / Single Line + Marker / Global Marker with RGB texture | Explicit off | Same fill sequence when RGB is supported. USB laser marker combinations with RGB disabled by the driver keep their depth-only start |
| Other Feature scans, depth-only scans and preview | Off | Off |

The RGB start sets RGB resolution, auto exposure, the 9 ms exposure limit and automatic white
balance before opening its reader. The white fill writes run during startup. Feature uses
ambient illumination for optional RGB texture. A failed RGB camera setup restores white fill
to off and allows the depth stream to continue. A failed LED or projector trigger write invokes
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

## Hardware checks

On a POP 4 over USB, start Hybrid HD + Color with the box around 210–260 mm. Verify
`0x707 200 600`, depth coverage, actual white fill and colour exposure, and that
`0x481 1 → 0xb04 1` keeps paired frames flowing. Stop and start another pass to verify
`0x483` precedes emitter shutoff and close, the white LED goes out, and the media server
accepts the next start. Compare Hybrid Feature with the LED off and check the same box
both with a visible platter and with the platter outside the frame. Check Wi-Fi and the
other supported RGB scan combinations for fill, texture and restart behavior.
