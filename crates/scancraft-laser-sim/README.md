# scancraft-laser-sim

Draws the infrared image pairs of the POP 4's laser modes (Cross Lines, Single Line) for shapes
known exactly, feeds them through the driver's frame decoding to the real laser code
(`scancraft-laser`) and compares the points with the truth. Development only: nothing in the app
uses it, and `scancraft-laser` must not depend on it.

## Status: NOT VALIDATED

The geometry is right (self-check below). The look of the images is only partly like a recording:

| Tested against the recording | Result |
| --- | --- |
| Cross Lines, other direction than the one tuned on, white paper, peaks 120 to 234 grey | width, centre, depth and repeat scatter and centre yield within their limits; **share of samples that become points too close to call**: 72.5 +- 1.1 % drawn, 81.5 % recorded, limit 10 points |
| Cross Lines, clipped lines | not drawn: all lines get the same power here, real ones differ |
| Single Line, clipped, white paper | **misses**: centre scatter 0.57 / 0.60 and repeat scatter 0.47 / 0.48 of the recorded (limit 0.67) |
| Single Line on the dark textured cover | not drawn alike: the cover's texture is missing |

So do not rank errors of the laser code with it, and do not choose or accept a fix by it, before
the points under "What is missing" are done and judged on a recording that was not used for
tuning. Numbers and reasons: `docs/reports/2026-12-23-laser-sim.md`.

## What is missing

- light spread around bright lines (halo of paper and lens; `Optics::halo` is an experiment, off),
- the higher noise of the Single Line stream (about 1.9 times the variance per grey),
- different power per line,
- where the cross light lies away from 190 to 250 mm (`CROSS_SHIFT` is measured there only), and on lines
  2 to 5 of section 0, where stretches stay up to 1.7 px off,
- a recording with many speckle patterns: the published one shows a single pattern, and one pattern
  alone moves the share of points by about 11 points (standard deviation),
- surface texture, motion blur, the Wi-Fi stream's JPEG, light entering plastic; shiny metal
  (`Look::shine`, `Look::mirror`) was never compared with a recording.

## How it works

Frame: rectified left optical frame, x right, y down, z forward, mm.

| Module | Job |
| --- | --- |
| `rig` | camera pair of a recording, or a nominal one (rounded numbers of the published calibration) |
| `sheets` | the true light sheets: one cone per cross line, fitted to the factory model and then moved to where the recorded light lies; the code under test gets the model, never the sheets |
| `scene` | an exact shape (`scancraft-synth`), its pose and how it reflects |
| `render` | raw images: 2 x 2 rays per pixel near a line, camera blur, speckle, noise, black level, clipping. `FROZEN` holds the eight tuned numbers |
| `truth` | where the light falls, followed from the projector (not from the cameras) |
| `trace` | runs the real code and names the stage that lost a sample; its points must equal the code's cloud bit for bit |
| `score` | good / off / wrong pair / lost, and the cause |
| `check` | the self-check with a clean plate |
| `measure`, `plain`, `patches`, `realism` | R1 to R8: line width, noise, centre scatter, brightness variation, depth scatter, repeat scatter, share of points, centre yield |

## Running it

The recording comes from `tools/testdata/fetch.sh usb-pop4-v1`. Keep every `SCANCRAFT_LASER_*`
variable unset (the tools stop otherwise). Write images and clouds outside the repository.

```
cargo test --release -p scancraft-laser-sim
SCANCRAFT_USB_DATA=<printed folder> cargo test --release -p scancraft-laser-sim --test recording -- --ignored
cargo run --release -p scancraft-laser-sim --example self_check -- [<pass>]
cargo run --release -p scancraft-laser-sim --example recording_stats -- <pass> [--patches] [--hashes]
cargo run --release -p scancraft-laser-sim --example fit_lights -- <pass>
cargo run --release -p scancraft-laser-sim --example realism -- <cross pass> judge
cargo run --release -p scancraft-laser-sim --example realism -- <single pass> judge 11000
```

`realism ... judge` draws 20 independent sets of 8 speckle patterns (`--sets`, `--seeds`) and judges each
value by its mean over the sets, give or take two standard errors. Never judge by one set.

`self_check` fails only when the simulator is wrong. It also reports where the laser code loses
points of a clean plate, as a share of all samples and of those where the factory model lies within
1.2 px of the light. Single Line loses 5 to 28 % there (88 % in one case), because its line is nearly
vertical in the image and the detector's half-pixel gate leaves rows without a centre. Cross Lines
lose up to 25 %: whole lines whose model is too far from the light.
