# Make Solid's tilt correction no longer breaks the solid where a pass barely overlaps the anchor (2026-11-30, chain fix-solid-tilt)

Branch `agent/j-20261130-105657-11a1`. It starts from `main` `98ee5cc` and merges the first solid-tilt build
`agent/j-20261129-142319-e95d` (merge commit `150d308`; its report is `2026-11-29-solid-tilt.md`). Scope:
`crates/scancraft-mesh/src/solid/prep.rs` (offset code), `solid.rs` (call site, config and report fields),
`solid/tests_offsets.rs`, a new scene in `crates/scancraft-synth` (add only) and the example
`synth_solid_corrections` (new flags and output).

Versions measured (release build, 6 cores, 2026-11-30):

| name | commit | what |
| --- | --- | --- |
| base | `98ee5cc` + the new scene (`scancraft-synth/src/scene.rs`, `scenes.rs` of this branch) | `main`: no tilt correction (a constant offset of one scan) |
| first | `150d308` + the new scene | the first tilt build as merged |
| new | `038ce5a` (31-scene, fault-free and app runs) / `452ecb2` (defect table) | this fix |
| fix 2 | `3c8a201` | review fixes (section 11); the numbers of sections 5-7 are the `new` build's unless section 11 says otherwise |

The scene files only add a scene and a `Region::Within` clip; base and first need them so that their `synth_eval` reads
the new scene's `truth.json` (and builds the same scene for `--fault-free`). The scene was committed in `4589187`; its
table clip was fixed in `038ce5a` (the inside passes' tables were clipped away), so take the two files from the branch
head, not from `4589187`. The data on disk was generated with the final scene code. Evaluation output is in `$HOME/eval` (outside the
repository).


## 1. What was wrong

The first build fits each non-anchor scan's correction (rotation about its overlap's centre, translation, depth bias
along its own normals) against all other scans' sheets, all the way towards the anchor and half way towards other moving
scans, and applies it to every point of the scan. Nothing looked at the pairs a correction was *not* fitted against.
On the real shell (S1 outside = anchor; S2, S3 inside) S2 is fitted almost only against S3 (S2 meets S1 on a few dozen
samples at the rim), so S2's tilt follows S3 and is carried out to where S2 meets S1: there the local offset went
0.056 -> 0.224 mm and Make Solid's genus 10 -> 22 with 11 self-intersections / 4 folded edges left after repair.

## 2. The new scene `shell_three_pass` (reproduction)

`crates/scancraft-synth/src/scenes.rs::shell_three_pass` (add only; `shell_two_pass` and every other scene unchanged):
the shell of `shell_two_pass` (120 x 80 x 35 mm, 2.5 mm wall, bosses, rib, screw holes, stripe, stickers), three passes:

| pass | sees | fault |
| --- | --- | --- |
| 1 outside (anchor) | as `shell_two_pass` pass 1 (no table) | none |
| 2 inside_a (like S2) | inside for x <= 20, plus the outer wall only in a 2 mm strip at the rim on the y = -40 side | 0.12 mm too deep; 0.20° about (0.2, 1, 0) through (-20, 0, 17) + (0.04, -0.06, 0.05) mm |
| 3 inside_b (like S3) | inside for x >= -20, plus the outer wall in a 6 mm strip at the rim on its three sides | 0.09 mm too deep; 0.12° about (1, 0.3, 0) through (20, 0, 17) + (-0.05, 0.03, 0.04) mm |

Both inside passes lie on their own table with clutter (as S2/S3) and have laser strays and streaks. The clips use a new
`Region::Within { shape }` (points where a signed-distance shape is <= 0). Overlap samples at the true poses (0.75 mm
cells): pair 1-2 **408** (the rim strip only), pair 1-3 4456, pair 2-3 25 184 (S2 vs S1 on the real part: 12-65).

Reproduced, on a smaller scale than on the real part (`synth_solid_corrections`, label isolation, true poses):

| variant (`synth_solid_corrections ... --truth-isolation` + flag) | genus | defects before -> after repair | pair 1-2 mean / RMS after (before 0.028 / 0.057) | pair 2-3 RMS after (before 0.092) |
| --- | --- | --- | --- | --- |
| `--no-offsets` (no equalisation at all) | 2 | (2, 24) -> **(0, 0)** | 0.028 / 0.057 | 0.092 |
| `--no-offset-checks` (= the first build) | **3** | (8, 45) -> **(2, 2)** | **0.065** / 0.075 | 0.041 |
| default (this fix) | 2 | (3, 39) -> **(0, 0)** | **0.010** / 0.042 | **0.042** |

(`--no-offset-checks` in the new binary is the first build: the first build's own binary gives the same genus 3 and
(8, 45) -> (2, 2) in `synth_solid_topology`.) So the first build's correction adds one handle and leaves 2 self-intersections and 2 folded edges after repair, and pass
2's junction with the anchor gets worse (mean 0.028 -> 0.065 mm, more than twice) while the inside passes agree better
(0.092 -> 0.041 mm RMS): the pattern of the real part. What I could not reproduce is the size (real: genus 10 -> 22,
11 / 4 defects). The faults were set once from the description and not tuned to make the regression larger; the real
part's handles sit at a sparsely scanned edge, beside the bosses and at the rim, places the synthetic passes cover more
evenly.

`synth_eval` (`--truth-isolation --no-align`, its own topology measure; no defect count) on the new scene:

| version | solid | failed features | probes |
| --- | --- | --- | --- |
| base `main` (old constant-offset rule) | 3 comp, **genus 4**, watertight | 18 | 22 / 135 |
| first build | 3 comp, genus 3, watertight | 10 | 94 / 135 |
| this fix | 3 comp, **genus 2**, watertight | 10 | 91 / 135 |

(`main`'s rule moves one whole scan by a constant offset; on this scene it moved the outside pass: the pass-1-only regions
end up 0.087 mm off the truth (`pass_offset.pass_1_only`) and the outer marker sites O1-O7 all fail. All versions have
three closed components.)

## 3. Which term makes the handles (ablation, new scene)

| variant | genus | defects after repair |
| --- | --- | --- |
| first build (tilt + bias) | 3 | (2, 2) |
| first build, `--no-bias` (tilt only) | 3 | (0, 2) |
| first build, `--no-tilt` (bias + offset only) | 2 | (0, 0) |
| no equalisation | 2 | (0, 0) |

The extra handle and the folded edges come from the **tilt** term; the depth bias alone changes nothing in the topology
here. With this fix, `--no-bias` gives genus 3 / (0, 0) (see section 10) and `--no-tilt` genus 2 / (0, 0). On
`shell_two_pass` (two passes, no pair the fit does not see) every variant, first build or fix, with or without tilt or
bias, gives genus 2 and (0, 0) after repair. Raw outputs: `$HOME/eval/abl1.txt` (first-build variants, binary before the
pinning), `abl2.txt` (`038ce5a`, both shells, all seven variants of `~/abl.sh`: `--no-offsets`, `--no-offset-checks`,
default, `--no-tilt`, `--no-bias`, `--no-offset-checks --no-tilt`, `--no-offset-checks --no-bias`).

## 4. The fix (`prep.rs`, offset code only)

1. **Pair check over every pair, cumulative.** The first round's overlap samples are kept and grouped per pair of scans
   (`a < b`, both directions, signed as `a` above `b`): one group per whole pair and one per 20 mm cell
   (`check_cell_mm`) with at least 8 samples (`check_min_samples`). After a round's candidate corrections are fitted,
   every group with a moving scan is predicted to first order (`Motion::along`: rotation x lever + translation + bias
   along the normal) with **all** corrections so far plus the candidates. A group fails when
   - a whole pair's |mean| or RMS offset grows by more than `pair_tolerance_mm` = 0.03 mm, or
   - a cell's |mean| grows by more than `cell_tolerance_mm` = 0.08 mm,
   against its value before the first round, and the candidates make it worse than the earlier rounds left it. Judging
   against the first round matters: my first attempt compared each round with its own start, on cells only (limit
   0.05 mm), and pass 2's junction still went from 0.028 to 0.091 mm mean over three rounds without any single round
   crossing the limit.
2. **What happens to the scan that fails** (blame: the moving scan of the pair that is not the anchor, else the one that
   moves; between two moving scans the one that moves more in that group): first it is **refitted with that pair pinned**
   (`pin_pairs`: the other scan's samples against it are added, and the pair weighs as much as the rest of its overlap,
   weight capped at 100), then its tilt is **halved**, then **dropped**, then the scan is **left alone** (later rounds:
   "no further correction"). Each step is a line in `SolidReport::scan_skips`, for example
   `the correction would take the mean offset to scan 1 over their overlap (centre (-21, -39, 2)) from 0.028 to 0.070 mm
   (limit +0.03 mm): refitted with that pair weighted up`. Levels and pins are kept over the rounds.
3. **Lever-arm limit.** For a fitted tilt, `d_in` = 90th percentile over the overlap samples of the rotation's
   displacement `|w x (x - c)|`, `far` = its maximum over all the scan's points. When `far > lever_ratio` (4) x `d_in`,
   the rotation is scaled so that it adds at most `lever_extra_mm` (0.1 mm) beyond the overlap's displacement, and
   translation and bias are refitted with that rotation fixed (`FitTerms::fixed_omega`). A rotation above the 0.6° cap
   is not scaled (it stays a misalignment). Reported in `scan_skips` ("tilt scaled to N %").
4. Samples towards a scan that does not move in a round pull all the way (they pulled half way, expecting the other scan
   to move the other half). "Does not move": the anchor, a scan left alone, and (review fix, `3c8a201`) any scan without a
   correction in that round: below the tolerance, too little overlap, refused as a misalignment, or dropped by the pair
   check. The first fit therefore runs up to three times until the set of scans that do not move is stable, and when the
   pair check takes a scan's correction away the candidates of the others are refitted against it.
   The pair check has a step budget of (n-1)(n+2) for n scans (each step adds a pin or lowers a level: up to n-2 pins and
   3 levels per moving scan); when it is used up the scan in violation is left alone ("the check's steps are used up"),
   so no round applies corrections with a violation left over.
5. `OffsetConfig::bias` / `SolidConfig::equalise_bias` (default on): fit the depth bias or not (ablation).
   `SolidConfig::offset_checks` (default on): off = the corrections as fitted (the first build's behaviour; for
   comparisons). `SolidReport::scan_pairs` (`PairOffset`, also in `to_json`): per pair samples, mean, RMS and worst cell
   before and after.

What this costs: one more `offset_samples` at the end when something was corrected (for `scan_pairs`), and the
predictions (linear in the samples). Time: section 7.

## 5. Results on the new scene (fix)

`synth_solid_corrections $HOME/synth shell_three_pass --truth-isolation` (commit `038ce5a`; head `4cfe826` prints the same):

```text
   solid: watertight true, 3 component(s), genus 2, defects (self-intersections, folded edges) (3, 39) -> (0, 0), wall median 2.464 mm
   scan 2 limited / left alone: the correction would take the mean offset to scan 1 over their overlap (centre (-21, -39, 2)) from 0.028 to 0.070 mm (limit +0.03 mm): refitted with that pair weighted up
   pair 1-2: 408 samples, mean +0.028 mm, RMS 0.057 mm, worst cell 0.106 mm  ->  408 samples, mean +0.010 mm, RMS 0.042 mm, worst cell 0.061 mm
   pair 1-3: 4456 samples, mean +0.071 mm, RMS 0.096 mm, worst cell 0.136 mm  ->  4599 samples, mean +0.032 mm, RMS 0.050 mm, worst cell 0.077 mm
   pair 2-3: 25184 samples, mean +0.009 mm, RMS 0.092 mm, worst cell 0.228 mm  ->  25102 samples, mean +0.005 mm, RMS 0.042 mm, worst cell 0.034 mm
   scan 2: 0.095 deg about (+0.03 -0.98 +0.19), shift at pivot (-0.024 +0.024 +0.059) mm, bias +0.037 mm, ...; pass RMS to truth 0.181 -> 0.175 mm
   scan 3: 0.087 deg about (-0.62 +0.78 +0.13), shift at pivot (+0.099 -0.050 -0.015) mm, bias +0.009 mm, ...; pass RMS to truth 0.147 -> 0.134 mm
```

* **Inside-pass agreement kept:** pair 2-3 RMS 0.092 -> **0.042 mm** (first build 0.041), worst cell 0.228 -> 0.034
  (first build 0.022).
* **Junction with the anchor:** pair 1-2 mean 0.028 -> **0.010 mm** (first build: 0.065), RMS 0.057 -> 0.042 (first
  build 0.075); pair 1-3 RMS 0.096 -> 0.050 (first build 0.058).
* **Agreement between the passes improves; the absolute error hardly changes.** RMS to the true surface 0.181 -> 0.175 and
  0.147 -> 0.134 mm (first build 0.179 / 0.134): the mean shifts are +0.019 / +0.015 mm against true depth biases of
  0.12 / 0.09 mm. Pass 3's fitted tilt axis (-0.62, 0.78, 0.13) is about 68 degrees off the true correction axis
  (-0.96, -0.29, 0). The correction brings the passes onto each other (pair RMS 0.09 -> 0.04), it does not recover each
  pass's true error: the overlap does not fix it.
* No genus / defect regression against no correction (genus 2, (0, 0) after repair); against `main` (old rule, genus 4 in
  `synth_eval`) fewer handles.
* Failed features (synth_eval): 18 (base) -> 10 (first) -> 10 (fix); probes 22 -> 94 -> 91. Per feature first -> fix:
  I1 centre -0.161 -> -0.132 mm, I2 -0.034 -> -0.041 (3 probes fail instead of 1), I3 -0.072 -> -0.083, screw hole 1
  3.43 -> 3.47 mm, wall pits -0.219 -> -0.195 mm, rim bead 0.143 -> 0.153 mm.


## 6. Must not regress (31 scenes, `synth_eval --truth-isolation --no-align`)

Summary (failed solid features / solid probes passed; `compare.py`):

| | base | first | fix |
| --- | --- | --- | --- |
| 30 old scenes | 101 / 2149 | 84 / 2279 | **84 / 2279** |
| 31 with `shell_three_pass` | 119 / 2171 | 94 / 2373 | 94 / 2370 |

* **First build -> fix: all 30 old scenes have identical summary lines** (failed features, probes, watertight, components,
  genus, every pass-offset number and marker-site centre). Only `shell_three_pass` differs (10 -> 10 features, 94 -> 91
  probes, genus 3 -> 2).
* **Base -> fix:** changed scenes `flat_two_pass_tilt` (5 -> 1 failed features), `flat_vents` (11 -> 6), `shell_two_pass`
  (18 -> 10), `shell_three_pass` (18 -> 10, genus 4 -> 2); no scene has more failed features or fewer probes; topology
  identical on the 30 old scenes (`compare.py` flags `shell_three_pass` as "REGRESSION" only because its genus changed:
  4 -> 2, fewer handles).
* `flat_two_pass_tilt` handled (step 0.144 -> 0.002 mm, M2 / M4 / M8-edge -0.004 / -0.003 / -0.013 mm),
  `flat_two_pass_offset` handled (step 0.011 -> 0.014 mm), as in the first build.
* Single-pass scenes: identical (the equalisation returns at once with fewer than two scans).
* Topology identical where no correction applies (`box_edges`, `perforated_grille`, `plate_screws_bosses_ribs`: base =
  first = fix).

Make Solid defects per multi-pass scene (`synth_solid_topology`, app pipeline, label isolation, true poses; genus /
(self-intersections, folded edges) after repair):

| scene | base | first | fix |
| --- | --- | --- | --- |
| box_edges | 0 / (0, 0) | 0 / (0, 0) | 0 / (0, 0) |
| flat_two_pass_offset | 0 / (0, 0) | 0 / (0, 0) | 0 / (0, 0) |
| flat_two_pass_tilt | 0 / (0, 0) | 0 / (0, 0) | 0 / (0, 0) |
| flat_vents | 5 / (0, 0) | 5 / (0, 0) | 5 / (0, 0) |
| perforated_grille | 141 / (0, 0) | 141 / (0, 0) | 141 / (0, 0) |
| plate_screws_bosses_ribs | 5 / (0, 0) | 5 / (0, 0) | 5 / (0, 0) |
| shell_two_pass | 2 / (0, 0) | 2 / (0, 0) | 2 / (0, 0) |
| **shell_three_pass** | 4 / (0, 0) | **3 / (2, 2)** | **2 / (0, 0)** |

(Before repair, base -> fix: the counts rise on the corrected scenes, e.g. `shell_two_pass` (0, 25) -> (3, 41), as in the
first build; the repair removes them all.) Wall median of `shell_three_pass` (true 2.5 mm): 2.354 -> 2.449 -> 2.464 mm;
screw-hole diameters (true 3.2 mm) 3.63 / 3.62 -> 3.43 / 3.45 -> 3.47 / 3.45 mm.

### Fault-free (`--truth-isolation --fault-free --no-align`, the 8 multi-pass scenes)

All summary lines identical base = first = fix (failed features, probes, topology, pass offsets), and the fix applies no
correction on `shell_three_pass` without faults (`synth_solid_corrections --fault-free`: both inside passes "below 0.03 mm",
pairs 0.036-0.038 mm RMS unchanged). (A first fault-free run showed a difference on `shell_three_pass`: the base and first
binaries had been built with the scene's earlier table clip and `--fault-free` regenerates the scene in memory; rebuilt
with the final scene files, the three are identical: 11/18 features, 123/135 probes, genus 2.)

### App isolation (`synth_eval $M --no-align`, 8 multi-pass scenes)

First build -> fix: every old scene identical; `shell_three_pass` 10 -> 10 failed features, 94 -> 91 probes, genus 3 -> 2
(6 components in all versions: table clutter). Base -> fix: `flat_two_pass_tilt` 5 -> 1, `flat_vents` 10 -> 6,
`shell_two_pass` 18 -> 10, `shell_three_pass` 18 -> 10 (genus 5 -> 2); the topology lines of `flat_vents` and
`shell_two_pass` change as in the first build (clutter in the isolated cloud, see the first build's report, M2).

### Stress check: the same scene with larger faults (not committed)

To see whether the regression grows with the fault, the scene was generated twice more with every fault of the inside
passes (tilt, shift, depth bias) scaled by k = 1.5 and 2 (a temporary `STRESS` factor in `shell_three_pass`, removed
again; data in `$HOME/synth-stress1.5`, `$HOME/synth-stress2`). `synth_solid_corrections` (genus / defects after repair;
pair 1-2 = pass 2 against the anchor, mean before -> after):

| k | no equalisation | first build (`--no-offset-checks`) | fix |
| --- | --- | --- | --- |
| 1 | genus 2, (0, 0) | genus **3**, **(2, 2)**; pair 1-2 0.028 -> **0.065** | genus 2, (0, 0); pair 1-2 0.028 -> 0.010 |
| 1.5 | genus 4, (0, 0) | genus 2, (0, 0); pair 1-2 0.036 -> **0.087** | genus 2, (0, 0); pair 1-2 0.036 -> 0.009 |
| 2 | genus 3, (0, 0) | genus 2, (0, 0); pair 1-2 0.045 -> **0.111** | genus 2, (0, 0); pair 1-2 0.045 -> 0.010 |

`synth_eval` (o->t RMS / probes / genus): k = 1.5 base 0.116 / 93 / 3, first 0.113 / 81 / 2, fix **0.098 / 84 / 2**;
k = 2 base 0.152 / 83 / 3, first 0.150 / 77 / 2, fix **0.130 / 83 / 2**.

So on the synthetic shell the **topology** effect of the far-carried tilt is small and not monotone in the fault (one
handle and two defects at k = 1, none at 1.5 and 2: the genus of these solids moves by one or two with small changes of
the input), while the **junction** effect is systematic: the first build makes pass 2's offset to the anchor 2.3-2.5 times
worse at every k, and the fix makes it 3-4.5 times better, with the other pairs as good as or better than the first build's
(pair 2-3 RMS 0.044 / 0.049 mm at k = 1.5 / 2, first build 0.045 / 0.049; pair 1-3 0.040 / 0.042, first build 0.067 /
0.083). The fix is also the closest to the truth at every k.

## 7. Time

Solid seconds of the 8 multi-pass scenes, label isolation, idle machine, first build and head (`4cfe826`, same results as
`038ce5a`) alternating: first 93.9 s -> head 93.1 s, then first 91.4 s -> head 88.5 s (-1 % / -3 %: no measurable cost; the
largest single scene, `shell_three_pass`, 20.1 / 19.2 s -> 18.7 / 17.9 s). The extra work is one `offset_samples` call at
the end when a correction was applied, and the linear predictions. The 31-scene totals of section 6 (base 220.5 s, first
203.7 s, fix 239.8 s) were taken while other builds and tests ran on the machine and are not comparable for time. Single-pass
scenes do not run any of this (the equalisation returns at once).

## 8. How to rerun

```text
. ~/.cargo/env; export CARGO_TARGET_DIR=$HOME/target
cargo run --release -j$(nproc) -p scancraft-synth --example synth_scenes -- $HOME/synth            # 31 scenes, ~400 MB
cargo run --release -j$(nproc) -p scancraft-synth --example synth_scenes -- $HOME/synth shell_three_pass   # only the new one
cargo build --release -j$(nproc) -p scancraft-synth --examples
E=$CARGO_TARGET_DIR/release/examples
M=two_pass,box_edges,flat_vents,perforated_grille,plate_screws,shell_three
$E/synth_eval $HOME/synth $HOME/eval/full-new "" --truth-isolation --no-align          # all 31 scenes, label isolation
$E/synth_eval $HOME/synth $HOME/eval/ff-new $M --truth-isolation --fault-free --no-align
$E/synth_eval $HOME/synth $HOME/eval/app-new $M --no-align                            # app isolation
$E/synth_solid_corrections $HOME/synth shell_three_pass --truth-isolation [--no-offset-checks] [--no-tilt] [--no-bias] [--no-offsets]
$E/synth_solid_topology $HOME/synth $M                                                # topology + defects per scene
python3 compare.py $HOME/eval/full-base $HOME/eval/full-new all|multi                 # 2026-11-29-solid-tilt.md appendix, + shell_three_pass in MULTI
```

Base and first-build binaries: `git worktree add ../wt-base 98ee5cc` (and `../wt-first 150d308`), copy
`crates/scancraft-synth/src/{scene,scenes}.rs` and `crates/scancraft-synth/examples/synth_solid_topology.rs` from the
branch head into each, and build with its own `CARGO_TARGET_DIR`. The first-build
behaviour is also `SolidConfig::offset_checks = false` (`--no-offset-checks`) in the new binary: on the new scene it gives
the first build's numbers (genus 3, defects (2, 2), pair 1-2 mean 0.065).

## 9. Tests (`solid/tests_offsets.rs`)

| test | on `main` (`98ee5cc`) | on the first build (`150d308`) | fix |
| --- | --- | --- | --- |
| `a_tilt_fitted_against_one_scan_is_not_carried_onto_the_anchor_where_it_meets_it` (new; planes: anchor x -80..-20 + a strip at 56..62; scan 3 bends 0.3 mm away from it; scan 2 overlaps scan 3 on -10..40 and the anchor only on the strip) | passes (no tilt: scan 2 is not moved, strip 0.000 mm) | **fails**: scan 2 sits 0.157 mm off the anchor on the strip | passes (< 0.035 mm, anchor unmoved, pair 1-2 mean not worse; resolved by the pinned refit, scan 2 still corrected (0.024° left); with `pin_pairs: false` by halving / dropping instead, strip also < 0.035 mm) |
| `a_tilt_seen_on_a_short_overlap_is_not_carried_far_beyond_it` (new; 0.2° over a 40 mm overlap, scan runs to x = 150) | passes (no tilt) | **fails**: far end moved 0.523 mm | passes (< 0.2 mm, "tilt scaled" listed) |
| `the_bias_can_be_switched_off` (new) | n/a (new API) | n/a | passes |
| `a_tilt_that_would_swing_a_long_scan_too_far_is_left_alone_and_said_so` (first build) | | | now runs with `lever_ratio: INFINITY` (the lever limit would scale that tilt first, which the new test covers) |
| the other 10 tests of the first build | | | pass unchanged |

Review fixes (`3c8a201`, section 11): `samples_towards_a_scan_that_does_not_move_pull_all_the_way` (fails on `163927a`:
scan 2 stays 0.050 mm off the scan that was refused as a misalignment), `four_scans_in_a_chain_all_follow_the_anchor` and
`make_solid_passes_the_anchor_and_the_check_switch_on_to_the_offsets` (`build_solid` on the strip scene: anchor / priority,
`offset_checks` on and off, `scan_skips`, `scan_pairs` and their JSON; the 4-scan and wiring tests also pass on
`163927a`, they guard the new step budget and the call site). Still not covered by a test: the forced "steps used up"
exit (no scene needs more than 3 steps) and halving a tilt the lever limit already scaled (`452ecb2`; no scene reaches it).

The old-code columns were run with the two new scenarios pasted into `prep.rs` of a worktree at each commit, calling that
commit's function (`equalise_scan_offsets(pts, 0.03, 0.4, 500)` on `main`, `equalise_scan_offsets_full(pts,
&OffsetConfig::default())` on the first build); the shim is not committed. The first test also asserts that the scene
breaks without the checks (`pair_tolerance_mm = cell_tolerance_mm = 0`, `lever_ratio = INFINITY`: strip > 0.05 mm), so it
cannot pass by the scene being too mild.

`cargo test --release -p scancraft-mesh --lib tests_offsets`: 17 passed (14 before the review fixes).

Workspace (`cargo test --release --workspace --no-fail-fast`, commit `4cfe826` + this report): **692 passed, 0 failed,
22 ignored.** A first run while the evaluations were loading the machine stopped at one app test
(`a_pass_whose_object_you_set_keeps_all_its_points_through_merge`: "the job did not finish" after its 20 s wait); it
passes alone and in the idle rerun (the first build's report saw the same kind of time-out). No compiler warnings in
`scancraft-mesh` or `scancraft-synth` (only the existing manifest warnings about unused dependencies of other crates).
`synth_catalogue` (ignored test, `SCANCRAFT_SYNTH_DATA=$HOME/synth`, 31 scenes, with the new entry
`("shell_three_pass", 9, 10, 84, 88)`): fails on one line only, `relief_fine: Reconstruct fails 6 features (limit 5)`.
That is Reconstruct (not touched here) and the same on base and the first build (`relief_fine` Reconstruct 2/8 features ok
in all three 31-scene runs): the limit predates `main`'s Reconstruct relief changes. `shell_three_pass` passes its limits
(Reconstruct 9 failed / 87 probes, Make Solid 10 / 91, watertight).

## 10. Open problems

(See section 11 for what the review changed; the limit that the pair gate only fires where a junction really gets worse
and is not shown on real data is item 1 there.)

* **Real scans not run** (no data here). What to look at on the three Revo shell scans: `SolidReport::scan_skips`
  (S2 should show "the correction would take the mean offset to scan 1 ... refitted with that pair weighted up", maybe
  followed by "tilt halved"), `scan_pairs` (pair S1-S2 after must not be worse than before + 0.03 mm; S2-S3 should keep
  most of the 0.089 -> 0.032 improvement), Make Solid genus / defects against `main` (10 / (0, 0)), the wall median
  (3.018 -> 3.098 mm with the first build) and the bracket hole free radius (1.61 -> 1.41 mm with the first build).
  With only 12-65 samples between S2 and S1 the pin weight is capped at 100 (pair weight about 1200-6500 against ~20 000
  of the rest), so the pinned refit may not hold the junction on its own; then the tilt is halved or dropped.
* **The pair check does not guarantee topology.** With the fix and the depth bias switched off (`--no-bias`) the new
  scene still gets genus 3 (defects (0, 0)) although every pair improves; whatever makes that handle is not visible in the
  pair offsets. Default settings (bias on) give genus 2.
* The tolerances (pair 0.03 mm on |mean| and RMS, cell 0.08 mm over 20 mm, lever 4 x / 0.1 mm, pin weight cap 100) are
  set from the synthetic scenes and the real numbers in the brief, not tuned on real data. The cell check is the one most
  likely to block a wanted correction where the error is not a rigid motion plus a normal bias (a bias along the scanner
  rays, as on the inside of `shell_two_pass`). None of the checks (pair, cell, lever) fires on any of the old multi-pass
  scenes (`synth_solid_corrections $HOME/synth two_pass,box_edges,flat_vents,perforated_grille,plate_screws
  --truth-isolation` lists only the existing "below 0.03 mm" skips of `box_edges`, `perforated_grille` and
  `plate_screws_bosses_ribs`).
* The predictions are first order about the first round's sample positions: the neglected term is about half the
  rotation angle times the displacement (< 0.5 % at the 0.6° cap, about 0.1 % at the 0.1° fitted here).
* `SolidReport::scan_skips` now also holds corrections that were applied but limited (lever, pin, halved); the name is
  the first build's. The app does not show it (out of scope here).
* `ScanCorrection::samples` counts the pinned pair's added samples as well.
* The real part's handles were far from the fitted overlap at a sparsely scanned edge; the synthetic passes have no such
  sparse edge. A scene with a pass that has a thinly covered region would be the next step if the real scans still show
  handles.

## 11. Review fixes (`3c8a201` and this report; code reviewer 4 low, measurement reviewer 2 medium + 3 low)

Both reviewers read `163927a`. Each finding was checked against the code and the measurements first.

| # | finding | verdict |
| --- | --- | --- |
| C1 | the pair-check loop is bounded by `4 n` iterations, nothing verified after it (18 > 16 steps possible for 4 scans) | **holds, fixed.** Budget (n-1)(n+2) (+ n steps that only leave scans alone, each removes a candidate, so it ends); no round applies corrections while a violation is left. The forced exit is not reached by any scene (no test of its own); a 4-scan chain test checks that four scans still converge. |
| C2 | scans without a correction in a round (below tolerance, too little overlap, refused) still count as "moving": their neighbours pull only half way; candidates fitted towards a scan the pair check drops are not refitted | **holds, fixed.** See section 4 item 4. Test `samples_towards_a_scan_that_does_not_move_pull_all_the_way` (fails before: 0.050 mm off). On `shell_three_pass` pair 1-3 mean after 0.032 -> 0.030, pair 2-3 RMS 0.042 -> 0.040, pair 1-2 mean 0.010 -> 0.008, RMS 0.042 -> 0.041; the 30 old scenes are identical to `163927a` (probes, features, topology), the new scene 91 -> 90 probes (I2: 3 -> 4 of 9 fail), genus 2 and defects (0, 0) unchanged. |
| C3 | no test reaches `build_solid`'s wiring, `Level::Skip`, 4 or more scans | **holds, fixed** except the forced exit (see C1): section 9. |
| C4 | merge commit `150d308` has author `agent-pool` | **true, not changed** (needs a rewrite of pushed history; whoever merges can rewrite on integration). Every commit since is by Pixelplanet. |
| M1 | the pair gate is not shown to catch the real case (rim-only overlap, 12-65 samples); thresholds come from one scene; the scene does not reproduce genus 10 -> 22 | **partly holds, no code change.** Variants of `shell_three_pass` with pass 2's rim strip cut to 85 / 137 / 43 / 19 pair samples (scratch edit of the scene, not committed; `--truth-isolation`, with / without `--no-offset-checks`) give pair 1-2 mean before -> after: 85: 0.045 -> **0.014** (0.072 unchecked); 137: 0.033 -> **0.009** (0.064); 43: 0.048 -> 0.059 (same unchecked); 19: 0.094 -> 0.072 (same). With 85 and 137 samples the gate fires and the pinned refit holds the junction; at 43 and 19 samples the junction does not get worse beyond the 0.03 mm tolerance (+0.011 mm; mean and RMS improve at 19, RMS and worst cell improve at 43), so there is nothing to catch: checked and unchecked are identical there. Genus is 2 and defects (0, 0) after repair in all eight runs, also unchecked, so the synthetic scene does not reproduce the real genus 10 -> 22 at any overlap size. The tolerances are absolute (0.03 / 0.08 mm) and come from this scene family plus the brief's numbers; they are untested on real data and whether they catch the real handles is **open** (section 10). |
| M2 | topology change vs `main` under app isolation: `flat_vents` genus 65 -> 144, 4 -> 3 components | **not a defect of the correction.** App isolation is wrong on this scene in every version (truth: 1 component, genus 5; with truth isolation base = first = fix = genus 5). The genus there depends on where a 0.05 mm shift puts a whole scan: with `--no-offsets` genus 130 (4 components), `--anchor 1` (the default) 144 (3), `--anchor 2` 69 (4), `main` 65. `main` moves scan 1 by -0.052 mm, the anchor rule moves scan 2 by +0.055 mm; the relative placement is the same (pair offsets RMS 0.066 -> 0.041). Probes 70 -> 90 and failed features 10 -> 6 improve. Reported, not changed: the isolation is the thing to fix there (open-issues 2.5). |
| M3 | raw (pre-repair) defects rise where a correction applies; the report quoted post-repair only | **holds, now reported.** `synth_solid_topology`, self-intersections, folded edges before repair, base -> fix 2: `shell_two_pass` (0, 25) -> (3, 41), `flat_vents` (0, 25) -> (2, 33), `flat_two_pass_tilt` (1, 12) -> (3, 25), `flat_two_pass_offset` (1, 28) -> (1, 17), `shell_three_pass` (7, 15) -> (1, 57) (first build (8, 45), `163927a` (3, 39)); all (0, 0) after the local repair (the first build's (2, 2) on `shell_three_pass` is gone). The folded-edge counts rise where the correction moves a pass by a tilt; the repair removes them all. If the real case's "11 self-intersections" were counted before the repair this is the number to watch. |
| M4 | the timing claim covers first vs head only; against `main` scenes with a correction cost 20-50 % more | **holds, corrected.** Make Solid seconds of the 8 multi-pass scenes, truth isolation, idle machine, alternating (two rounds): `main` 64.2 / 63.9 s, first 70.1 / 68.5 s, fix 2 70.0 / 69.6 s: **+9 % / +9 % against `main`** (first +9 % / +7 %), under the 15 % limit; the fix itself adds nothing measurable over the first build. Per scene against `main`: `flat_vents` 8.4 -> 10.6 s (+26 %), `shell_three_pass` 13.7 -> 15.4 s (+12 %), `shell_two_pass` 13.4 -> 14.7 s (+10 %), `flat_two_pass_tilt` +6 %, single-offset and clean scenes +-0 %. All of it is from the first build (more rounds, `offset_samples` for the check and for the report); not reduced here. |
| M5 | "both inside passes closer to the truth" is only marginally true | **holds, wording corrected** (section 5): agreement between the passes improves (pair RMS 0.09 -> 0.04), the absolute error 0.181 -> 0.175 / 0.147 -> 0.134 mm hardly. |

Reruns after the fixes (`bin-fix2` = `3c8a201`, same commands as sections 6 and 8):
* 31 scenes, `--truth-isolation --no-align`: all 30 old scenes **identical** to `163927a` (failed features, probes, topology);
  `shell_three_pass` 10 failed features, 90 probes (was 91), watertight, genus 2.
* Fault-free (8 multi-pass scenes) and app isolation: identical to `163927a` except the one probe above.
* Tests: `cargo test --release -p scancraft-mesh -p scancraft-synth`: 140 + 29 passed, 0 failed (5 ignored).
