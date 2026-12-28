# Joint tracking across Hybrid HD passes, 28 December 2026

## Review

Based on `c3837fa7`. The app default stays off. No scanner, driver or project changes.

* **A / F1**. Confirmed a real startup lockout, separate from the missing white illumination in D.
  The live colour stream can lag depth. The driver pairs using `ColorSync::take_match`, which returns
  immediately before the first arrival. Without a colour keyframe the joint evidence check could
  prevent creating one. Commit `20a8a0a9` lets shape bootstrap a reference. On the unsupported
  smooth printed simulator vase the old fit lost 54/55 with late, black, sparse or entirely missing RGB.
  The 16-frame regression lost zero in all four cases. Maximum rotation errors were 1.25°, 0.67°,
  0.67° and 6.52°. Without RGB the round shape cannot establish its spin.
* **F2**. Partially reproduced. On SC3 after 25 frames, 4.5° or 6° extra during a pause
  cost zero frames, with maximum error 0.30° or 0.31°. Eight missing pictures cost three.
  With 30 missing, the first returning views had only 0–2 supporting matches and the run lost
  35/55. Returning to a known side reduced that to 28/55, with the last four tracking.
  Retaining motion across an arbitrary pause cannot establish a pose. Kept the evidence checks.
* **F3**. Confirmed. The simulator could find the support and bypass joint registration. The app
  test now forces no support on the round version-2 scene and checks accepted joint starts in both
  replay logs as well as equality with live simulator poses. Added pipeline coverage in `2d1ec9e5`.
* **F4**. Confirmed. An explicitly rejected fit advanced the last decision from 0 to 100 ms.
  Commit `77be41c8` commits motion, support, misfit and follow count after the rejection gates.
  The same test kept time 0 after the fix.

## D. Insufficient print

The five Feature recordings have the white light off. The review measured mean RGB intensity
6.2–8.0/255 on picture 200. Their unlit views test missing evidence. The lit Color recordings
allow a paired comparison against shape on the same depth. A unified mode would need white
illumination. On the scanner compare synchronized depth, invalid pixels, exposure, timing,
surface position and tracking on identical lit and unlit sweeps before changing that driver rule.

The first fix alone lost 1317/1320 on F2, 1007/1037 on F3, 1208/1211 on F75, 1264/1353 on XF
and 1673/1675 on XFs. A fixed requirement of 80 depth-backed features recovered those passes
but lost 147 on C60, 147 on C2 and 112 on C3. C60 sticker p95 rose from 0.61 to 20.96 mm.
One proposal to resume colour still lost 959 on F3. A weak view could start the fit but
could not sustain it.

## Weak print fallback, version 3

`f86d5a5c` adds `anchor,edge,joint,shape-fallback`. The branch default remains 0. Version 2
retains weight 8 and its original joint selection after the review fixes. Version 3 sends frames
without enough depth-backed print to the Feature registration path without a colour hint.
The first picture can seed the map. To resume after shape tracking, require an anchor-quality
colour estimate and another supported proposal on the next picture. Once established, joint
tracking can use weaker matches. These checks reuse the colour tracker's storage, proposal and
anchor requirements. No brightness threshold, turn rate, axis or recording ID decides a pose.

On all five unlit recordings, zero losses, zero accepted joint starts. RMS degrees from a steady
turn (retrospective robust fit as in the earlier report) were F2 2.108, F3 3.366, F75 0.570,
XF 0.480 and XFs 0.566. This preserves shape tracking, including F3's existing drift.
Every lit unperturbed pose and state matched version 2. The regression with four blank frames,
print, eight blank frames and print again verified shape tracking and joint fits in both lit spans.

## Same lit pictures, Feature versus joint

Hybrid HD replay with movement, weak fringes and one-layer fusion. Same depth perturbation as
[the previous report](2026-12-28-turntable-firm.md), original then seeds 11, 29 and 53.
These perturbation runs used joint version 2. The version-3 equality check above is on original
depth. The independent sticker trajectory was never supplied to either tracker. For each
tracked picture, compare the reconstructed positions of twelve reference points rotating with
the stickers to their temporal medians and average point distances. Report p95 over those pictures.
Spread is maximum pairwise angular distance on pictures tracked in all four runs. Turn ratio
and median processing time are for the unperturbed run.

| Pass | Fit | Lost | Sticker p95 mm | Max spread ° | Turn ratio | ms |
|---|---|---|---|---|---|---|
| C2 | Feature | 0/0/0/0 | 92.46/93.86/92.78/90.99 | 23.02 | .3931 | 42.2 |
| C2 | Joint | 0/0/0/0 | 2.34/2.48/2.39/2.41 | .74 | .9915 | 49.8 |
| C3 | Feature | 0/0/0/0 | 93.52/95.61/93.28/91.65 | 19.52 | .2762 | 44.2 |
| C3 | Joint | 0/0/0/0 | 2.07/2.06/2.15/2.56 | 1.42 | .9965 | 53.0 |
| C60 | Feature | 177/80/6/396 | 37.13/34.97/22.87/31.34 | 4.78 | .9876 | 46.3 |
| C60 | Joint | 0/0/0/0 | .61/.57/.66/.61 | .57 | .9995 | 51.55 |
| XC | Feature | 0/0/0/0 | 3.03/3.44/3.27/3.29 | 3.58 | .9952 | 46.2 |
| XC | Joint | 0/0/0/0 | 1.97/1.99/2.04/1.99 | 1.66 | .9993 | 54.3 |
| XCs | Feature | 0/0/0/0 | 3.11/3.22/2.99/3.22 | 1.39 | .9881 | 44.0 |
| XCs | Joint | 0/0/0/0 | 1.60/1.56/2.51/1.69 | 1.91 | .9985 | 53.4 |

All twenty paired comparisons favour joint on sticker p95, even XCs where spread worsens.
The median overhead versus Feature was 5.25–9.4 ms. This exceeds the requested 5 ms in these
runs. The shared laptop was not verified idle, so this is not an idle benchmark.

## Handheld

These are logged frames with recorded depth settings. HC is lit, HF is unlit. Joint uses
`anchor,edge,joint,all-scope` at 8. Adaptive adds `shape-fallback`. Both are offline overrides,
never a new handheld capture default. Feature on HC is a tracking-only change on lit inputs.
The HF experiments force Color on the dark frames as a negative control. A jump here means
more than 3° or 10 mm between consecutive tracked inputs, including real movement. Local
scatter is median RMS in mm about a quadratic patch within 2 mm at up to 10,000 random cloud
points (at least 16 neighbours, excluding nearly linear samples). Small partial clouds can
score well. Lost excludes inputs with no geometry.

| Pass | Fit | Lost | Jumps | Maximum ° / mm | Median ms | Points | Scatter |
|---|---|---|---|---|---|---|---|
| HC1 (1267) | Feature | 31 | 16 | 6.70 / 43.42 | 44.2 | 1925009 | .495 |
| HC1 | Plain Color | 55 | 13 | 3.52 / 16.07 | 47.7 | 1878598 | .499 |
| HC1 | Joint | 59 | 10 | 3.56 / 15.98 | 48.5 | 1804440 | .503 |
| HC1 | Adaptive | 61 | 10 | 3.56 / 15.99 | 49.0 | 1809935 | .503 |
| HC2 (2012) | Feature | 105 | 12 | 3.25 / 18.06 | 37.5 | 1707975 | .519 |
| HC2 | Plain Color | 133 | 8 | 3.18 / 13.93 | 44.3 | 1692705 | .521 |
| HC2 | Joint | 1566 | 0 | 2.24 / 8.87 | 47.7 | 560526 | .472 |
| HC2 | Adaptive | 837 | 2 | 3.21 / 14.71 | 45.9 | 894910 | .514 |
| HF1 (1475) | Feature | 139 | 35 | 3.90 / 17.50 | 37.7 | 1494113 | .488 |
| HF1 | Joint | 1231 | 1 | 1.82 / 11.79 | 54.9 | 307889 | .432 |
| HF1 | Adaptive | 727 | 38 | 8.87 / 22.63 | 47.3 | 743204 | .560 |
| HF2 (1073) | Feature | 63 | 35 | 4.53 / 18.11 | 41.4 | 1568173 | .597 |
| HF2 | Joint | 573 | 4 | 2.48 / 12.12 | 54.6 | 790796 | .593 |
| HF2 | Adaptive | 455 | 17 | 2.60 / 14.98 | 52.1 | 918249 | .605 |

### What the returning views support

Use identical recorded sensor keyframes for both trajectories. For each later tracked keyframe,
take the closest earlier view under each trajectory (degrees + mm/5), at least 100 inputs back,
within 20° and 90 mm. Use the union, subsampling in time. Transform earlier samples into the later
sensor frame. Compare nearest rays within .003 normalized units, normal agreement >.9, incidence
cosine magnitude >.5. Require ≥300 comparable rays in at least one solution. Front counts the
earlier surface in front of the later one by over 2 mm point-to-plane. Double counts separations
of 2–10 mm in either direction, a proxy for double layers. Occlusions can also produce these.
Counts are repeated observations, not unique vertices. The denominator varies with overlap.

| Pair | Views | Comparable rays | Front | Double | Median of pair median absolute residuals mm |
|---|---|---|---|---|---|
| HC1 Feature / Joint | 237 | 765713 / 762910 | 459 / 772 | 1077 / 1437 | .226 / .239 |
| HC2 Feature / Joint | 66 | 163006 / 161095 | 137 / 206 | 457 / 634 | .224 / .244 |
| HC1 Color / Adaptive | 235 | 766399 / 761644 | 482 / 753 | 1135 / 1414 | .229 / .237 |
| HC2 Color / Adaptive | 178 | 431946 / 430752 | 804 / 892 | 1819 / 2069 | .241 / .250 |
| HF1 Feature / Adaptive | 106 | 126247 / 124748 | 271 / 403 | 700 / 871 | .285 / .305 |
| HF2 Feature / Adaptive | 170 | 548238 / 549373 | 793 / 764 | 2448 / 2367 | .301 / .302 |

Largest translation disagreements on shared tracked pictures (zero-based processed indices):

* HC1 Feature versus Joint at 1207 reached 15.50 mm and 4.05°. Color versus Adaptive at
  1215 reached 26.29 mm and 9.12°. Neither peak had a comparable return in the sample.
  At 76→783 Feature has 7 double samples versus Joint's 27, and .32 versus .38 mm median
  residual. The repeated surface favours Feature overall. It cannot certify the last sweep.
* HC2 Feature versus Joint peaked at 443 (3.84 mm, 3.09°), just before Joint stopped tracking
  most of the scan. At 70→280 Feature had .22 mm versus .30 mm. For Color versus Adaptive,
  index 1551 differs by 10.03 mm and 2.33°. At 1450→1550 Adaptive wins locally, with 12 front
  conflicts versus 53, and 30 double samples versus 97. It still misses much of the surface.
* HF1 and HF2 Feature versus Joint peaked at 243 (3.85 mm, .96°) and 187 (9.17 mm, 1.65°).
  The corresponding Adaptive maxima were at 676 (4.51 mm) and 187 (9.04 mm).
  Returns favour Feature on HF1 and are mixed on HF2. At 286→969 Adaptive has 12 doubles
  versus 19 and .31 versus .34 mm. Neither dark pass supports adding colour.

## Simulator, shape and motion

I compared poses to the simulator trajectory in the first camera frame. Each cell gives
**lost / misplaced · p95 degrees / mm**. Lost includes skipped frames. Misplaced means
a reported pose over 3° or 10 mm from truth, including poses that may never reach fusion.
These are reporting bounds only. Percentiles use sorted index floor(0.95 n) among reported
poses. A dash means only the first pose survived. Translation is camera position error,
different from the sticker measure above.

I used the SC3 vase with no static clutter, centred, 72 frames at 0.75° per frame, and
forced no support. The first Hybrid HD run used the direct-depth fixture's short 150 mm
distance, 12 mm print cells and 0.2 contrast. Changes by row were as follows.

* Shape uses the three-object scene at 265 mm with uniform RGB (145). Round removes print.
  Sheet uses paper 42 at 235 mm with the vase out of view.
* Side makes a full turn in 240 pictures at 1.5° each. It combines printed and blank
  renders by which half of a 38 mm radius cylinder the colour ray meets, an approximation.
* Reverse alternates 12 moving and six stopped frames until frame 36, then runs nine
  before reversing. Uneven uses a sinusoidal rate with amplitude 1.6 and period 35 frames.
* Hand uses that uneven profile in SHH freehand mode, with a 40 mm offset, hand turn
  starting at frame two, 0.5° nominal step and no forced support override.

| Scene | Feature | Plain Color | Joint | Adaptive |
|---|---|---|---|---|
| shape | 12/33 · 5.64/22.94 | 14/37 · 7.51/30.53 | 0/33 · 4.78/19.34 | 12/33 · 5.64/22.94 |
| round | 0/67 · 51.00/111.86 | 0/67 · 51.00/111.86 | 71/0 · — | 0/67 · 51.00/111.86 |
| sheet | 0/68 · 50.99/175.17 | 0/0 · 0.15/0.84 | 0/0 · 0.22/0.70 | 0/0 · 0.22/0.70 |
| side | 0/235 · 171.00/259.03 | 0/235 · 171.00/259.03 | 239/0 · — | 0/235 · 171.00/259.03 |
| reverse | 0/67 · 23.25/52.36 | 0/67 · 23.25/52.36 | 71/0 · — | 0/67 · 23.25/52.36 |
| uneven | 0/68 · 54.18/118.36 | 0/68 · 54.18/118.36 | 71/0 · — | 0/68 · 54.18/118.36 |
| hand | 0/67 · 35.92/101.04 | 0/67 · 34.27/97.34 | 71/0 · — | 0/67 · 35.92/101.04 |

Adaptive matched Feature on the distinctive scene, including 33 misplaced poses.
The printed sheet held. On the smooth unprinted vase, Adaptive reported the same false
spin as Feature relative to truth. Neither the fallback nor the current support checks
reliably identify this ambiguity. On side, reverse, uneven and hand the short-range Hybrid
run recorded no joint fits with Adaptive.

With direct depth instead, Joint and Adaptive both lost zero and misplaced zero on reverse,
uneven and hand (p95 0.16°, 0.21°, 0.15°). On side, Joint lost 152/240 but misplaced zero.
Adaptive lost zero but misplaced **156/240**. A return of print does not guarantee that the
intervening poses were right.

### Hybrid control at 275 mm

I moved the camera to 275 mm with a 180–395 mm depth window and used 6 mm cells at full
contrast except on the blank vase. Distance and texture changed together. This control
cannot separate their effects.

| Scene | Feature | Plain Color | Joint | Adaptive |
|---|---|---|---|---|
| reverse | 0/68 · 23.25/95.98 | 0/68 · 23.00/94.83 | 0/64 · 8.58/33.47 | 0/64 · 8.58/33.47 |
| uneven | 0/69 · 54.18/216.92 | 0/69 · 52.36/210.05 | 0/66 · 17.27/65.47 | 0/66 · 17.27/65.47 |
| hand | 0/66 · 23.71/114.98 | 0/61 · 11.52/54.07 | 0/0 · 1.18/4.26 | 0/0 · 1.18/4.26 |
| side | 0/237 · 171.00/474.84 | 0/238 · 171.10/476.72 | 0/234 · 171.22/484.01 | 0/234 · 171.20/484.00 |
| round | 0/68 · 51.00/205.05 | 0/68 · 51.00/205.05 | 0/68 · 51.00/205.05 | 0/68 · 51.00/205.05 |

At 275 mm Adaptive misplaced 234 of 240 poses on the one-sided print and 68 of 72 on the blank vase. The hand turn held. Joint and Adaptive still misplaced 64/72 on reversal and
66/72 at uneven speed, even though all frames reported poses. A smooth vase can rotate
without any distinctive change in depth. Counting successful fits cannot establish whether
the print constrained that rotation. I found no reliable weak-spin flag here and kept the
requested shape fallback. No rate or axis correction was added.

## Tests

Ran release tests of scancraft-slam, scancraft-color, scancraft-pipeline and scancraft
with `--no-fail-fast` and `--skip discovery`. Across those targets 1,691 passed, two failed,
76 were ignored and two filtered out. Both failures were in the app.

* `track_again_after_a_check_on_a_tracked_again_pass_keeps_the_link` reported a recording
  that had not closed.
* `track_again_second_run_says_it_starts_from_the_recordings_settings` unwrapped None.

Both passed on each of three paired retries with the same release binary. The full run
remains a failure. The cause was not established. I left both workflows untouched.
The simulator comparisons above used separate temporary release probes.

## Recommendation

**Keep Feature and Color separate and limit version 3 to testing lit Color turntable
passes with print visible throughout the turn.** I would enable no additional default.
The five lit passes support that trial. The handheld losses, wrong poses on smooth parts
and unverified speed budget rule out wider use. Steps 2–4 failed the acceptance criteria,
so I did not run the conditional AI mask experiment.
