# Make Solid corrects a tilted pass, not only a constant offset (2026-11-29, chain solid-tilt)

Branch `agent/j-20261129-142319-e95d`. Scope: `crates/scancraft-mesh/src/solid/prep.rs` (offset code),
`solid.rs` (call site, config and report fields), `solid/tests_offsets.rs`, one new example in
`crates/scancraft-synth/examples/`. Numbers: the 30 synthetic scenes, release build, 4 cores, 2026-11-29.
Baseline = `eabc025` (`main`), after = `3199abd` (first run) and `b6d7b72` (after the review fixes of section 7;
the 30-scene numbers of sections 2-3 were re-measured on it and are the same except two p99 values in the
third decimal and the bias/translation split noted there). Evaluation output is outside the repository (`$HOME/eval`).

## 1. Method

`prep::equalise_scan_offsets(pts, &OffsetConfig) -> Vec<ScanCorrection>` (was: one median offset along the
normals for one scan, chosen by "most partners, then fewest points").

1. **Samples** (`offset_samples`, as before: one point per 0.75 mm cell of each scan with at least 5
   same-facing points of other scans within 1 mm and 0.6 mm of their mean plane), now with position,
   the plane's normal `n`, the point's own normal and the offset `d` (the old code threw all but `d`
   away).
2. **Anchor.** Every scan but the anchor gets a correction. The anchor is `SolidConfig::anchor_scan`,
   else the first of `scan_priority` (the most trusted scan) that is present, else the **lowest scan id**
   (pass 1 in synth; in the app `solid_input` numbers the included, placed passes in list order, so it is the
   first listed pass, which is *not necessarily* the reference pass). It never moves, even with the fewest
   points (the shell case). `SolidReport::anchor_scan` records the one used. Passing the app's reference
   pass / priority into `make_solid` (`apps/`, out of scope here) is a follow-up; until then the first listed
   pass is the immovable one.
3. **Fit** (`fit_motion`) per non-anchor scan: first-order motion about the centroid of its samples,
   `u(x) = w x (x - c) + t + b n`, 7 parameters (3 rotation scaled by a 25 mm lever so that all are mm,
   3 translation, depth bias `b` along the point's own normal). Residual `f d + n . u` with `f = 1`
   against the anchor and `f = 0.5` against another moving scan (that one moves the other half). Huber
   loss (0.05 mm), 4 IRLS rounds, each solved with a **truncated pseudo-inverse of the 7x7 information
   matrix**: sample sigma 0.15 mm (a 0.75 mm cell is neither independent nor free of hatching), and an
   eigen-direction is fitted only if the overlap fixes it to 0.03 mm, otherwise it stays at zero.
   This is the gate for weak evidence: on a 2-4 mm plate-edge strip a rotation about an in-plane axis has a
   lever of 1-2 mm and is never fitted; sliding along a plane, rotation about its normal, and
   `t_z` against `b` on one face are not separated (min-norm: they share the correction equally, which on
   one face is the same surface).
4. **Gates**: a correction whose RMS over the samples is below 0.03 mm is not applied (first round; 0.0075
   later), rotation above 0.6 deg or translation / bias above 0.4 mm is a misalignment and is skipped
   (as the old |offset| <= 0.4 mm rule), a scan needs >= 500 samples. One scan: returns at once.
5. **Apply** to all measured points of the scan (`p' = R p + T + b R n`, `n' = R n`), also beyond the
   overlap, then measure again; at most 3 rounds (a chain of scans converges through the middle scan, see
   the test). The result is a `ScanCorrection` per scan (`SolidReport::scan_corrections`, in
   `to_json`); `scan_shifts: Vec<(u8, f32)>` is kept (now the mean shift along the normals).
6. **Markers.** Listed markers with `scan == Some(s)` move with scan `s` (`prep::correct_markers`: their
   centres sit on that scan's surface); `scan == None` stay. Ablation (`SOLID_NO_MARKER_MOVE`, temporary
   code, not committed), label isolation: `flat_two_pass_offset` and `_tilt` identical, `shell_two_pass`
   9 failed features without moving the markers, 10 with (O6-end's centre 0.040 -> 0.045 mm tips one
   probe, I3's visible ring goes: noise); the choice is the consistent one and a wash in the data.
7. `SolidConfig::equalise_tilt = false` gives offsets only (the ablation `tests_offsets` uses).

## 2. Results, label isolation (`--truth-isolation --no-align`), all 30 scenes

Commands (all numbers below):

```text
. ~/.cargo/env; export CARGO_TARGET_DIR=$HOME/target
cargo run --release -j$(nproc) -p scancraft-synth --example synth_scenes -- $HOME/synth
cargo build --release -p scancraft-synth --examples      # at eabc025 for the baseline binaries, 3199abd for after
M=two_pass,box_edges,flat_vents,perforated_grille,plate_screws
synth_eval $HOME/synth $HOME/eval/base      --truth-isolation --no-align
synth_eval $HOME/synth $HOME/eval/base-app  $M --no-align
synth_eval $HOME/synth $HOME/eval/base-ff   $M --truth-isolation --fault-free --no-align
synth_overlap $HOME/synth
synth_solid_corrections $HOME/synth $M --truth-isolation [--fault-free] [--no-tilt] [--anchor N]
python3 compare.py $HOME/eval/base $HOME/eval/new1 multi|all     # appendix
```

(`new1*` = the same three runs with the new binaries; `base2` = the baseline label-isolation run repeated on an
idle machine for the timing.)

30 scenes: failed features **101 -> 84**, probes passed **2149 -> 2279**. 26 scenes (all single-pass ones
and `box_edges`, `perforated_grille`, `plate_screws_bosses_ribs`) have identical summary lines (the diff of
`synth_eval`'s log, timings removed, has 4 changed solid lines: `flat_two_pass_offset`, `_tilt`,
`flat_vents`, `shell_two_pass`; Reconstruct lines are all identical). No scene has more failed features, fewer
probes, or a different watertightness / components / genus.

```text
scene                                  fails    probes topo same       solid s
box_edges                             4->4      22->22        True    6.4->7.4   
flat_two_pass_offset                  1->1      85->85        True   14.4->11.5  
flat_two_pass_tilt                    5->1      53->84        True   13.4->10.7  
flat_vents                           11->6      91->112       True   18.6->16.0  
perforated_grille                     1->1     282->282       True    7.0->5.7   
plate_screws_bosses_ribs              5->5      69->69        True   12.6->9.3   
shell_two_pass                       18->10     26->104       True   28.2->23.6  
total solid seconds 100.6 -> 84.1 (-16.4 %)
regressions: none

scene                          handled        step        bias     p1 only   others only     overlap
box_edges                    True->True +0.001->+0.001 +0.004->+0.004 -0.003->-0.003 -0.003->-0.003   -0.004->-0.004
flat_two_pass_offset         True->True +0.011->+0.014 +0.013->+0.016 -0.002->-0.002 -0.013->-0.016   -0.010->-0.009
flat_two_pass_tilt           False->True +0.144->+0.002 +0.142->+0.004 -0.001->-0.001 +0.142->-0.004   +0.004->-0.002
flat_vents                   False->True +0.031->+0.035 +0.082->+0.032 -0.051->+0.002 -0.082->-0.032   +nan->+nan
perforated_grille            False->False +0.057->+0.057 +0.052->+0.052 +0.002->+0.002 +0.005->+0.005   -0.052->-0.052
plate_screws_bosses_ribs     True->True +0.048->+0.048 +0.045->+0.045 +0.003->+0.003 -0.045->-0.045   +nan->+nan
shell_two_pass               False->True +0.074->+0.010 +0.147->+0.010 -0.075->-0.000 -0.147->+0.010   -0.073->+0.001

marker-site centre_dev_mm (features with fails or changed by > 0.02 mm), before -> after:
  flat_two_pass_offset         plane    centre_dev None->None  fails ['5 of 13 probes failed', 'waviness: relief std 0.015 mm', 'relief p99 0.043 mm', 'bead 0.078 mm proud beside an edge']->['5 of 13 probes failed', 'waviness: relief std 0.015 mm', 'relief p99 0.044 mm', 'bead 0.059 mm proud beside an edge']
  flat_two_pass_tilt           M2       centre_dev 0.158->-0.004  fails ['9 of 9 probes failed', 'centre +0.158 mm off', 'site rms 0.156 mm']->[]
  flat_two_pass_tilt           M4       centre_dev 0.119->-0.003  fails ['9 of 9 probes failed', 'centre +0.119 mm off', 'site rms 0.120 mm']->[]
  flat_two_pass_tilt           M7       centre_dev -0.038->-0.006  fails []->[]
  flat_two_pass_tilt           M8-edge  centre_dev 0.198->-0.013  fails ['9 of 9 probes failed', 'centre +0.198 mm off', 'site rms 0.197 mm']->[]
  flat_two_pass_tilt           plane    centre_dev None->None  fails ['9 of 13 probes failed', 'waviness: relief std 0.070 mm', 'relief p99 0.177 mm', 'bead 0.093 mm proud beside an edge']->['6 of 13 probes failed', 'waviness: relief std 0.015 mm', 'relief p99 0.044 mm']
  flat_two_pass_tilt           overlap  centre_dev None->None  fails ['1 of 5 probes failed']->[]
  flat_vents                   M1-near-slot6 centre_dev -0.047->0.003  fails ['5 of 9 probes failed', 'site rms 0.051 mm']->[]
  flat_vents                   M2-near-slot1.5-end centre_dev -0.048->0.003  fails ['4 of 9 probes failed']->[]
  flat_vents                   M3       centre_dev -0.042->0.011  fails ['2 of 9 probes failed']->[]
  flat_vents                   M4       centre_dev -0.049->0.007  fails ['4 of 9 probes failed']->[]
  flat_vents                   slot-1.5 centre_dev None->None  fails ['3 of 14 probes failed']->['2 of 14 probes failed']
  flat_vents                   slot-2   centre_dev None->None  fails ['4 of 14 probes failed', 'bead 0.057 mm proud beside an edge']->['1 of 14 probes failed', 'bead 0.051 mm proud beside an edge']
  flat_vents                   slot-3   centre_dev None->None  fails ['3 of 14 probes failed']->['2 of 14 probes failed']
  flat_vents                   slot-6   centre_dev None->None  fails ['1 of 14 probes failed', 'bead 0.120 mm proud beside an edge']->['2 of 14 probes failed']
  flat_vents                   groove-2x1 centre_dev None->None  fails ['1 of 6 probes failed', 'width 2.20 mm (true 2.00)']->[]
  flat_vents                   groove-1x0.5 centre_dev None->None  fails ['2 of 6 probes failed', 'width 1.22 mm (true 1.00)']->['1 of 6 probes failed']
  shell_two_pass               O1-top   centre_dev -0.074->-0.002  fails ['9 of 9 probes failed', 'centre -0.074 mm off', 'site rms 0.074 mm']->[]
  shell_two_pass               O2       centre_dev -0.07->0.005  fails ['9 of 9 probes failed', 'centre -0.070 mm off', 'site rms 0.072 mm']->[]
  shell_two_pass               O3       centre_dev -0.084->-0.009  fails ['9 of 9 probes failed', 'centre -0.084 mm off', 'site rms 0.083 mm']->[]
  shell_two_pass               O4       centre_dev -0.084->-0.011  fails ['9 of 9 probes failed', 'centre -0.084 mm off', 'site rms 0.085 mm']->[]
  shell_two_pass               O5-side  centre_dev -0.04->0.004  fails ['3 of 9 probes failed']->[]
  shell_two_pass               O6-end   centre_dev 0.0->0.045  fails ['2 of 9 probes failed']->['1 of 9 probes failed']
  shell_two_pass               O7-side  centre_dev -0.097->0.002  fails ['9 of 9 probes failed', 'centre -0.097 mm off', 'site rms 0.099 mm']->[]
  shell_two_pass               I1       centre_dev -0.267->0.059  fails ['9 of 9 probes failed', 'centre -0.267 mm off', 'site rms 0.271 mm']->['5 of 9 probes failed', 'centre +0.059 mm off', 'site rms 0.057 mm']
  shell_two_pass               I2       centre_dev -0.098->0.069  fails ['9 of 9 probes failed', 'centre -0.098 mm off', 'site rms 0.102 mm']->['8 of 9 probes failed', 'centre +0.069 mm off', 'site rms 0.066 mm']
  shell_two_pass               I3       centre_dev -0.148->0.031  fails ['9 of 9 probes failed', 'centre -0.148 mm off', 'site rms 0.143 mm']->['1 of 9 probes failed']
  shell_two_pass               wall     centre_dev None->None  fails ['6 of 12 probes failed', 'a stray layer inside the material under 24 % of the window', 'pits down to -0.311 mm']->['4 of 12 probes failed', 'a stray layer inside the material under 23 % of the window', 'pits down to -0.120 mm']
  shell_two_pass               stripe   centre_dev None->None  fails ['8 of 8 probes failed']->[]
  shell_two_pass               screw_hole-1 centre_dev None->None  fails ['diameter 3.57 mm (true 3.20)']->['diameter 3.49 mm (true 3.20)']
  shell_two_pass               screw_hole-2 centre_dev None->None  fails ['diameter 3.64 mm (true 3.20)']->['diameter 3.49 mm (true 3.20)']
  shell_two_pass               boss-1   centre_dev None->None  fails ['4 of 4 probes failed', '3 extra surface(s) across the pilot (capped or bridged)', 'a surface on the pilot axis is 1.71 mm off']->['2 of 4 probes failed', '3 extra surface(s) across the pilot (capped or bridged)', 'a surface on the pilot axis is 1.95 mm off']
  shell_two_pass               boss-2   centre_dev None->None  fails ['4 of 4 probes failed', '3 extra surface(s) across the pilot (capped or bridged)', 'a surface on the pilot axis is 1.80 mm off']->['2 of 4 probes failed', '3 extra surface(s) across the pilot (capped or bridged)', 'a surface on the pilot axis is 1.95 mm off']
  shell_two_pass               rib      centre_dev None->None  fails ['2 of 3 probes failed']->[]
  shell_two_pass               rim      centre_dev None->None  fails ['8 of 8 probes failed', 'bead 0.062 mm proud beside an edge']->['8 of 8 probes failed', 'bead 0.080 mm proud beside an edge']
```

Done criteria:
* `flat_two_pass_tilt`: `handled` False -> **True** (step 0.144 -> 0.002, bias 0.142 -> 0.004); the sites only
  pass 2 sees: M2 +0.158 -> **-0.004**, M4 +0.119 -> **-0.003**, M8-edge +0.198 -> **-0.013** mm (limit 0.05);
  failed features 5 -> 1; probes 53 -> 84.
* `shell_two_pass`: `pass_1_only` -0.075 -> **-0.000** (the outside pass, the anchor, is not moved);
  `other_passes_only` -0.147 -> **+0.010** (aim 0.07); `handled` True; failed features 18 -> 10, probes 26 -> 104.
  The wall-only overlap does constrain it: 12 440 samples, 7 of 7 directions fixed, offsets RMS 0.098 ->
  0.044 mm. Remaining misfit: the inside sites I1, I2 are +0.059 / +0.069 mm high, I3 +0.031: the true
  error of that pass is a depth bias along the *scanner rays*, not along the surface normals, so one
  rigid motion + one normal bias cannot take all of it.
* `flat_two_pass_offset` stays handled (step 0.011 -> 0.014 mm, relief p99 0.043 -> 0.044).
* `flat_vents` (edge-strip overlap, 0.1 mm too deep): handled False -> True, 11 -> 6 failed features,
  probes 91 -> 112, and no tilt invented (fit 0.003 deg, 4 directions observed): the bias half-corrects the
  bottom face (0.088 -> 0.044 mm RMS to the truth). `plate_screws_bosses_ribs` (declared 0.05 mm) and
  `perforated_grille` (no fault): the fitted field is below the 0.03 mm gate, nothing applied.
* `box_edges` (no fault): no correction.

Time (`solid.seconds`, 30 scenes, baseline repeated idle): **231.9 s -> 241.5 s (+4.1 %)** (limit 15 %).
The first baseline run (100.6 s for the 7 multi-pass scenes) was taken while I was compiling and is only good
for the metrics.

### Fault-free (`--truth-isolation --fault-free`, 7 multi-pass scenes)

All logs identical to the baseline (failed features, probes, topology, every summary line) and
`synth_solid_corrections --fault-free` reports **no correction applied in any of the 7 scenes** (so
<= 0.02 mm and <= 0.02 deg):

```text
== box_edges  (68805 points, 7.0 s, 0 listed markers)
   no correction applied
== flat_two_pass_offset  (51844 points, 10.3 s, 11 listed markers)
   no correction applied
== flat_two_pass_tilt  (51934 points, 10.1 s, 11 listed markers)
   no correction applied
== flat_vents  (97377 points, 16.2 s, 4 listed markers)
   no correction applied
== perforated_grille  (54952 points, 5.5 s, 0 listed markers)
   no correction applied
== plate_screws_bosses_ribs  (75117 points, 11.2 s, 5 listed markers)
   no correction applied
== shell_two_pass  (165683 points, 23.4 s, 13 listed markers)
   no correction applied
scene                                  fails    probes topo same       solid s
box_edges                             4->4      22->22        True    7.5->7.2   
flat_two_pass_offset                  1->1      84->84        True   11.0->10.9  
flat_two_pass_tilt                    1->1      84->84        True   11.1->11.2  
flat_vents                            6->6     112->112       True   17.1->17.4  
perforated_grille                     1->1     282->282       True    6.2->6.0   
plate_screws_bosses_ribs              4->4      70->70        True   11.3->11.2  
shell_two_pass                        6->6     123->123       True   22.3->22.0  
total solid seconds 86.5 -> 86.0 (-0.7 %)
regressions: none

scene                          handled        step        bias     p1 only   others only     overlap
box_edges                    True->True +0.001->+0.001 +0.004->+0.004 -0.003->-0.003 -0.003->-0.003   -0.004->-0.004
flat_two_pass_offset         True->True +0.002->+0.002 +0.003->+0.003 -0.002->-0.002 -0.001->-0.001   -0.003->-0.003
flat_two_pass_tilt           True->True +0.001->+0.001 +0.002->+0.002 -0.001->-0.001 -0.002->-0.002   -0.002->-0.002
flat_vents                   True->True +0.001->+0.001 +0.002->+0.002 +0.002->+0.002 +0.002->+0.002   +nan->+nan
perforated_grille            False->False +0.057->+0.057 +0.052->+0.052 +0.002->+0.002 +0.005->+0.005   -0.052->-0.052
plate_screws_bosses_ribs     True->True +0.002->+0.002 +0.002->+0.002 +0.002->+0.002 +0.000->+0.000   +nan->+nan
shell_two_pass               True->True +0.003->+0.003 +0.003->+0.003 +0.000->+0.000 +0.000->+0.000   +0.003->+0.003

marker-site centre_dev_mm (features with fails or changed by > 0.02 mm), before -> after:
```

### App isolation (`synth_eval ... $M --no-align`, 7 multi-pass scenes)

No new failures: `flat_two_pass_tilt` 5 -> 1, `flat_vents` 10 -> 6, `shell_two_pass` 18 -> 10, the others
equal; probes up or equal. The topology line changes for two scenes with clutter in the isolated cloud
(`flat_vents` 4 comp / genus 65 -> 3 / 144, `shell_two_pass` 7 comp -> 5, genus 2): there the table is part of
the "object" and the components / genus are those of the clutter, not of the part (the label-isolation runs
above keep their topology). The `compare.py` flag "REGRESSION" in the table below is that line only.

```text
scene                                  fails    probes topo same       solid s
box_edges                             5->5      21->21        True   11.8->11.3  
flat_two_pass_offset                  1->1      85->85        True    9.2->11.1  
flat_two_pass_tilt                    5->1      53->84        True   12.6->11.4  
flat_vents                           10->6      70->90       False  113.9->128.0   <-- REGRESSION
perforated_grille                     3->3     282->282       True    0.7->0.6   
plate_screws_bosses_ribs             12->12     18->18        True    8.0->8.1   
shell_two_pass                       18->10     26->104      False   25.1->27.2    <-- REGRESSION
total solid seconds 181.1 -> 197.7 (+9.2 %)
regressions: ['flat_vents', 'shell_two_pass']

scene                          handled        step        bias     p1 only   others only     overlap
box_edges                    True->True +0.001->+0.001 +0.003->+0.003 -0.002->-0.002 -0.002->-0.002   -0.003->-0.003
flat_two_pass_offset         True->True +0.011->+0.014 +0.013->+0.016 -0.002->-0.002 -0.013->-0.016   -0.010->-0.009
flat_two_pass_tilt           False->True +0.144->+0.002 +0.142->+0.004 -0.001->-0.001 +0.142->-0.004   +0.004->-0.002
flat_vents                   False->True +0.033->+0.032 +0.083->+0.029 -0.050->+0.003 -0.083->-0.029   +nan->+nan
perforated_grille            True->True           ?           ? +nan->+nan +nan->+nan   +nan->+nan
plate_screws_bosses_ribs     False->False +0.702->+0.702 +0.750->+0.750 -0.750->-0.750 -0.048->-0.048   +nan->+nan
shell_two_pass               False->True +0.074->+0.010 +0.147->+0.010 -0.075->-0.000 -0.147->+0.010   -0.073->+0.001

marker-site centre_dev_mm (features with fails or changed by > 0.02 mm), before -> after:
  flat_two_pass_offset         plane    centre_dev None->None  fails ['5 of 13 probes failed', 'waviness: relief std 0.015 mm', 'relief p99 0.043 mm', 'bead 0.078 mm proud beside an edge']->['5 of 13 probes failed', 'waviness: relief std 0.015 mm', 'relief p99 0.044 mm', 'bead 0.059 mm proud beside an edge']
  flat_two_pass_tilt           M2       centre_dev 0.158->-0.004  fails ['9 of 9 probes failed', 'centre +0.158 mm off', 'site rms 0.156 mm']->[]
  flat_two_pass_tilt           M4       centre_dev 0.119->-0.003  fails ['9 of 9 probes failed', 'centre +0.119 mm off', 'site rms 0.120 mm']->[]
  flat_two_pass_tilt           M7       centre_dev -0.038->-0.006  fails []->[]
  flat_two_pass_tilt           M8-edge  centre_dev 0.198->-0.013  fails ['9 of 9 probes failed', 'centre +0.198 mm off', 'site rms 0.197 mm']->[]
  flat_two_pass_tilt           plane    centre_dev None->None  fails ['9 of 13 probes failed', 'waviness: relief std 0.070 mm', 'relief p99 0.177 mm', 'bead 0.093 mm proud beside an edge']->['6 of 13 probes failed', 'waviness: relief std 0.015 mm', 'relief p99 0.044 mm']
  flat_two_pass_tilt           overlap  centre_dev None->None  fails ['1 of 5 probes failed']->[]
  flat_vents                   M1-near-slot6 centre_dev -0.061->-0.003  fails ['6 of 9 probes failed', 'centre -0.061 mm off', 'site rms 0.057 mm']->['1 of 9 probes failed']
  flat_vents                   M2-near-slot1.5-end centre_dev -0.041->0.008  fails ['2 of 9 probes failed']->[]
  flat_vents                   M3       centre_dev -0.041->0.013  fails ['3 of 9 probes failed']->[]
  flat_vents                   M4       centre_dev -0.037->0.011  fails []->[]
  flat_vents                   slot-1.5 centre_dev None->None  fails ['4 of 14 probes failed', 'bead 0.052 mm proud beside an edge']->['2 of 14 probes failed']
  flat_vents                   slot-2   centre_dev None->None  fails ['2 of 14 probes failed', 'bead 0.066 mm proud beside an edge']->[]
  flat_vents                   slot-3   centre_dev None->None  fails ['9 of 14 probes failed', 'closed at 5 of 5 places']->['6 of 14 probes failed', 'closed at 5 of 5 places']
  flat_vents                   slot-4   centre_dev None->None  fails ['11 of 14 probes failed', 'closed at 5 of 5 places', 'bead 0.360 mm proud beside an edge']->['10 of 14 probes failed', 'closed at 5 of 5 places', 'bead 0.332 mm proud beside an edge']
  flat_vents                   slot-6   centre_dev None->None  fails ['12 of 14 probes failed', 'closed at 5 of 5 places', 'bead 0.217 mm proud beside an edge']->['11 of 14 probes failed', 'closed at 5 of 5 places', 'bead 0.526 mm proud beside an edge']
  flat_vents                   groove-2x1 centre_dev None->None  fails ['1 of 6 probes failed', 'width 2.20 mm (true 2.00)']->[]
  flat_vents                   groove-1x0.5 centre_dev None->None  fails ['2 of 6 probes failed', 'width 1.25 mm (true 1.00)']->['2 of 6 probes failed']
  shell_two_pass               O1-top   centre_dev -0.074->-0.002  fails ['9 of 9 probes failed', 'centre -0.074 mm off', 'site rms 0.074 mm']->[]
  shell_two_pass               O2       centre_dev -0.07->0.005  fails ['9 of 9 probes failed', 'centre -0.070 mm off', 'site rms 0.072 mm']->[]
  shell_two_pass               O3       centre_dev -0.084->-0.009  fails ['9 of 9 probes failed', 'centre -0.084 mm off', 'site rms 0.083 mm']->[]
  shell_two_pass               O4       centre_dev -0.085->-0.011  fails ['9 of 9 probes failed', 'centre -0.085 mm off', 'site rms 0.085 mm']->[]
  shell_two_pass               O5-side  centre_dev -0.04->0.003  fails ['3 of 9 probes failed']->[]
  shell_two_pass               O6-end   centre_dev 0.0->0.045  fails ['2 of 9 probes failed']->['1 of 9 probes failed']
  shell_two_pass               O7-side  centre_dev -0.097->0.002  fails ['9 of 9 probes failed', 'centre -0.097 mm off', 'site rms 0.099 mm']->[]
  shell_two_pass               I1       centre_dev -0.267->0.059  fails ['9 of 9 probes failed', 'centre -0.267 mm off', 'site rms 0.271 mm']->['5 of 9 probes failed', 'centre +0.059 mm off', 'site rms 0.057 mm']
  shell_two_pass               I2       centre_dev -0.098->0.069  fails ['9 of 9 probes failed', 'centre -0.098 mm off', 'site rms 0.102 mm']->['8 of 9 probes failed', 'centre +0.069 mm off', 'site rms 0.066 mm']
  shell_two_pass               I3       centre_dev -0.148->0.031  fails ['9 of 9 probes failed', 'centre -0.148 mm off', 'site rms 0.143 mm']->['1 of 9 probes failed']
  shell_two_pass               wall     centre_dev None->None  fails ['6 of 12 probes failed', 'a stray layer inside the material under 24 % of the window', 'pits down to -0.311 mm']->['4 of 12 probes failed', 'a stray layer inside the material under 23 % of the window', 'pits down to -0.120 mm']
  shell_two_pass               stripe   centre_dev None->None  fails ['8 of 8 probes failed']->[]
  shell_two_pass               screw_hole-1 centre_dev None->None  fails ['diameter 3.57 mm (true 3.20)']->['diameter 3.49 mm (true 3.20)']
  shell_two_pass               screw_hole-2 centre_dev None->None  fails ['diameter 3.64 mm (true 3.20)']->['diameter 3.49 mm (true 3.20)']
  shell_two_pass               boss-1   centre_dev None->None  fails ['4 of 4 probes failed', '3 extra surface(s) across the pilot (capped or bridged)', 'a surface on the pilot axis is 1.71 mm off']->['2 of 4 probes failed', '3 extra surface(s) across the pilot (capped or bridged)', 'a surface on the pilot axis is 1.95 mm off']
  shell_two_pass               boss-2   centre_dev None->None  fails ['4 of 4 probes failed', '3 extra surface(s) across the pilot (capped or bridged)', 'a surface on the pilot axis is 1.80 mm off']->['2 of 4 probes failed', '3 extra surface(s) across the pilot (capped or bridged)', 'a surface on the pilot axis is 1.95 mm off']
  shell_two_pass               rib      centre_dev None->None  fails ['2 of 3 probes failed']->[]
  shell_two_pass               rim      centre_dev None->None  fails ['8 of 8 probes failed', 'bead 0.060 mm proud beside an edge']->['8 of 8 probes failed', 'bead 0.080 mm proud beside an edge']
```

## 3. Recovered motion against the truth (`synth_solid_corrections --truth-isolation`)

Declared fault of each pass (`synth_overlap`, at the true poses) and the correction fitted:

```text
== box_edges  (68805 points, 7.9 s, 0 listed markers)
   scan 1 upright      declared: depth bias 0.000 mm, offset [0.0, 0.0, 0.0] mm, pose error 0.000 deg about (1.00 0.00 0.00) + [0.0, 0.0, 0.0] mm
   scan 2 turned_over  declared: depth bias 0.000 mm, offset [0.0, 0.0, 0.0] mm, pose error 0.000 deg about (1.00 0.00 0.00) + [0.0, 0.0, 0.0] mm
   no correction applied
== flat_two_pass_offset  (51844 points, 12.0 s, 11 listed markers)
   scan 1 top          declared: depth bias 0.000 mm, offset [0.0, 0.0, 0.0] mm, pose error 0.000 deg about (1.00 0.00 0.00) + [0.0, 0.0, 0.0] mm
   scan 2 top-right    declared: depth bias 0.150 mm, offset [0.0, 0.0, 0.0] mm, pose error 0.000 deg about (1.00 0.00 0.00) + [0.0, 0.0, 0.0] mm
   scan 2: 0.011 deg about (+0.24 +0.56 -0.79), shift at pivot (+0.000 -0.002 +0.052) mm, bias +0.069 mm, mean shift +0.114 mm; 5923 samples, 6 directions, offsets RMS 0.121 -> 0.032 mm; pass RMS to truth 0.136 -> 0.085 mm; mean signed distance away from the overlap -0.099 -> -0.000 mm (4005 pts)
== flat_two_pass_tilt  (51934 points, 11.8 s, 11 listed markers)
   scan 1 top          declared: depth bias 0.000 mm, offset [0.0, 0.0, 0.0] mm, pose error 0.000 deg about (1.00 0.00 0.00) + [0.0, 0.0, 0.0] mm
   scan 2 top-right    declared: depth bias 0.000 mm, offset [0.0, 0.0, 0.0] mm, pose error 0.250 deg about (-0.00 -1.00 -0.00) + [0.0, 0.0, 0.1] mm
   scan 2: 0.254 deg about (+0.00 +1.00 +0.03), shift at pivot (-0.000 -0.001 -0.095) mm, bias -0.001 mm, mean shift -0.139 mm; 6103 samples, 6 directions, offsets RMS 0.110 -> 0.031 mm; pass RMS to truth 0.201 -> 0.084 mm; mean signed distance away from the overlap +0.230 -> +0.009 mm (4092 pts)
== flat_vents  (97377 points, 16.8 s, 4 listed markers)
   scan 1 top          declared: depth bias 0.000 mm, offset [0.0, 0.0, 0.0] mm, pose error 0.000 deg about (1.00 0.00 0.00) + [0.0, 0.0, 0.0] mm
   scan 2 bottom       declared: depth bias 0.100 mm, offset [0.0, 0.0, 0.0] mm, pose error 0.000 deg about (1.00 0.00 0.00) + [0.0, 0.0, 0.0] mm
   scan 2: 0.003 deg about (+0.01 -0.16 -0.99), shift at pivot (+0.001 -0.001 +0.002) mm, bias +0.053 mm, mean shift +0.051 mm; 2943 samples, 4 directions, offsets RMS 0.065 -> 0.038 mm; pass RMS to truth 0.088 -> 0.044 mm; mean signed distance away from the overlap NaN -> NaN mm (0 pts)
== perforated_grille  (54952 points, 6.6 s, 0 listed markers)
   scan 1 top          declared: depth bias 0.000 mm, offset [0.0, 0.0, 0.0] mm, pose error 0.000 deg about (1.00 0.00 0.00) + [0.0, 0.0, 0.0] mm
   scan 2 bottom       declared: depth bias 0.000 mm, offset [0.0, 0.0, 0.0] mm, pose error 0.000 deg about (1.00 0.00 0.00) + [0.0, 0.0, 0.0] mm
   no correction applied
== plate_screws_bosses_ribs  (75117 points, 11.0 s, 5 listed markers)
   scan 1 top          declared: depth bias 0.000 mm, offset [0.0, 0.0, 0.0] mm, pose error 0.000 deg about (1.00 0.00 0.00) + [0.0, 0.0, 0.0] mm
   scan 2 bottom       declared: depth bias 0.050 mm, offset [0.0, 0.0, 0.0] mm, pose error 0.000 deg about (1.00 0.00 0.00) + [0.0, 0.0, 0.0] mm
   no correction applied
== shell_two_pass  (165683 points, 23.9 s, 13 listed markers)
   scan 1 outside      declared: depth bias 0.000 mm, offset [0.0, 0.0, 0.0] mm, pose error 0.000 deg about (1.00 0.00 0.00) + [0.0, 0.0, 0.0] mm
   scan 2 inside       declared: depth bias 0.150 mm, offset [0.0, 0.0, 0.0] mm, pose error 0.220 deg about (0.93 0.37 0.00) + [0.025757416545304227, -0.019393541363260575, 0.060125319452529025] mm
   scan 2: 0.215 deg about (-0.93 -0.38 +0.01), shift at pivot (-0.041 +0.056 -0.182) mm, bias +0.071 mm, mean shift +0.140 mm; 12440 samples, 7 directions, offsets RMS 0.098 -> 0.044 mm; pass RMS to truth 0.184 -> 0.103 mm; mean signed distance away from the overlap -0.119 -> +0.033 mm (190 pts)
```

* `flat_two_pass_tilt`: truth 0.25 deg about y + 0.1 mm up (`synth_overlap`'s own fit: 0.249 deg, +0.099 mm);
  fitted **0.254 deg about (0, 1, 0.03)**, shift -0.095 mm (the inverse), bias -0.001. The mean signed
  distance of pass 2 to the true surface away from the overlap: +0.230 -> +0.009 mm.
* `shell_two_pass`: truth 0.22 deg about (0.93, 0.37, 0) + (0.026, -0.019, 0.060) mm and 0.15 mm depth bias;
  fitted **0.215 deg about (-0.93, -0.38, 0.01)** (the inverse axis, so the angle is recovered to 0.005 deg),
  bias 0.071 along the normals; signed distance away from the overlap -0.119 -> +0.033 mm.
* `flat_two_pass_offset`: 0.15 mm too deep -> bias +0.069 and shift +0.052 along z (the
  `t_z`/`b` pair is not separable on one face; together +0.114 mm mean, signed distance away from the overlap -0.099 -> -0.000).

## 4. Open problems

* A depth bias is along the scanner's rays, a rigid motion + a normal bias is a model: the inside of the shell keeps
  +0.06 mm at sites I1 / I2. A per-scan view-direction bias (pass has one scanner position) would be the next term.
* A chain converges through at most 3 rounds (tested: three scans in a row); more rounds cost another
  `offset_samples` (a neighbour search over the cells of every scan); rounds after the first stop as soon as
  nothing is left to apply.
* The anchor is the lowest scan id; the app should pass its reference pass (`anchor_scan`).
* The marker choice is a wash in the data (see 1.6).
* Real scans (Revo shell scans) not run: no data here. The caps (0.6 deg, 0.4 mm) are from the synthetic
  faults; the notes give Revo's Align All residual as 0.2-0.27 deg and 0.4-0.8 mm, so a real 0.8 mm translation
  would be above the 0.4 mm cap (and the 0.6 mm sample window) and be left alone; check before raising `max_mm`.
* `CATALOGUE_LIMITS` (`synth/src/eval_tests.rs`) was not touched; the scenes that improved could be tightened to
  the new failed-feature counts: `flat_two_pass_tilt` 1, `flat_vents` 6, `shell_two_pass` 10 (label isolation).

## 5. Tests (`solid/tests_offsets.rs`, new)

Old-code column: re-checked by the measurement reviewer with the new tests behind a shim for the old signature
(my own first table said "guard" for three tests that in fact fail on the old code).

| test | on the old code (`eabc025`) |
| --- | --- |
| `a_tilted_pass_is_brought_onto_the_reference_also_beyond_the_overlap` (0.25 deg + 0.1 mm: < 0.03 mm at both ends, middle and pass-2-only part, anchor untouched; tilt off leaves 0.15+ mm) | fails: pass 2 at x -20..-17 is -0.080 mm off |
| `the_anchor_never_moves_even_with_the_fewest_points` (+ configured anchor) | fails (the small scan 1 was moved) |
| `a_pair_that_overlaps_only_along_the_edge_strip_gets_an_offset_but_no_tilt` | fails (the old rule moves the fewest-points scan: shift +0.08, wrong sign); with the observability gate off the new code builds 0.30 deg on the strip |
| `a_chain_of_scans_follows_the_anchor_through_the_middle_scan` | fails (no chaining) |
| `listed_markers_move_with_their_scan_and_the_others_stay` | fails (no marker move) |
| `a_plain_offset_is_still_removed_and_a_single_scan_is_left_alone`, `a_rotation_beyond_the_cap_is_a_misalignment_and_left_alone`, existing `scan_offset_is_equalised_and_a_rough_layer_dropped` | pass |
| review fixes: `the_most_trusted_scan_is_the_anchor_even_with_a_higher_id`, `scans_left_alone_are_reported_with_the_reason` | new API |
| review fixes: `a_tilt_that_would_swing_a_long_scan_too_far_is_left_alone_and_said_so`, `an_offset_seen_on_one_face_is_a_bias_along_the_normals_also_on_the_scans_other_faces` | fail with the cap / the bias preference switched off (`max_displacement_mm` 80, `BIAS_SCALE` 1: wall moves 0.058 instead of 0.1 mm) |

## 6. Test totals

First run (`3199abd`): `cargo test --release --workspace`: 672 passed, 0 failed, 21 ignored (the measurement
reviewer saw one of the app's wait-for-job tests time out under parallel load in two full runs, a different
one each time, both passing alone; not touched by this diff). After the review fixes see section 7. `synth_catalogue` (ignored test, with
`SCANCRAFT_SYNTH_DATA=$HOME/synth`): passed. No compiler warnings in `scancraft-mesh`.

## 7. Review fixes (code review + measurement review, 8 findings, 7 distinct)

Commit `b6d7b72`. Measurements re-run with the same commands (`new3*` directories; tables of sections 2-3 are
those numbers, `cmp3-*`).

| # | finding | verdict | action / evidence |
| --- | --- | --- | --- |
| C1 / M1 (medium) | default anchor "lowest id" is not the app's reference or most trusted pass; the eval cannot see a wrong anchor (`--anchor 2` moves the true pass: flat_two_pass_tilt pass 1 0.249 deg / 0.103 mm, its distance to the truth away from the overlap 0.000 -> -0.074 mm) | **holds** (in the library; the app wiring is in `apps/`, out of scope) | default is now `anchor_scan`, else the first present scan of `scan_priority`, else the lowest id (`prep::resolve_anchor`); `SolidReport::anchor_scan` records it. Test `the_most_trusted_scan_is_the_anchor_even_with_a_higher_id`. The report wording above is corrected. Still open: `app::make_solid` must pass its reference pass (the synth pipeline has no priority, so every synth number is unchanged). |
| C2 (low) | on one face translation along the normal and bias are collinear; the min-norm split gives each half, the old code applied the full offset along the normals everywhere | **holds in principle, neutral on the data** | the bias column is scaled by 3 in the fit (`BIAS_SCALE`): on a bare single face the bias takes 90 %. Test with a wall only the corrected scan sees (moves 0.1 mm along its normal; with scale 1 only 0.058). On the 7 synthetic scenes nothing changes (centre_dev of every feature within 0.02 mm between the two variants; the split in `synth_solid_corrections` stays 0.052 mm lift / 0.069 mm bias for flat_two_pass_offset because the sticker flanks fix it in the data). So it is **not** the cause of the shell's I1 / I2 residual (+0.059 / +0.069 mm unchanged). |
| C3 (low) | anchor silently falls back when the configured one is absent; caps are per round and per overlap centre, a barely-observed tilt is extrapolated across a long scan | **holds** | `SolidReport::anchor_scan` (the one used); new cap `max_displacement_mm` = 0.8: rotation x the scan's farthest point from the overlap centre + translation + bias, summed over rounds; a scan beyond it is left alone and listed. Test `a_tilt_that_would_swing_a_long_scan_too_far_is_left_alone_and_said_so` (0.4 deg over a scan 440 mm long). No scene of the catalogue is affected (identical results). |
| C4 (low) | `f = 0.5` against non-anchor scans: two moving scans overlapping only each other each move half the gap | **by design, wording** | stated plainly: such a pair drifts from the anchor by half its relative error per round (the pair closes the gap between them; with a third scan overlapping the anchor the chain test shows it converging in three rounds). No code change. |
| C5 (note) | edge-strip test only rotates about y; marker test planar | accepted | the z rotation is seen from opposite side walls and *is* fitted when observable (lever = wall length); no assertion added. |
| M2 (low) | app-isolation topology (flat_vents 4 comp / genus 65 -> 3 / 144, shell 7 -> 5 comp) and shell app-isolation time +16-21 % | **topology: not a problem; time: partly real** | label-isolation topology is identical on all 30 scenes; the app-isolation meshes are dominated by table clutter (616 k vertices vs 127 k of the part), the clean-up changes which clutter pieces join. Time, shell app isolation, 3 alternating pairs (base / new): solid 28.0 / 29.5 / 24.9 s vs 29.4 / 28.9 / 30.5 s (mean 27.5 -> 29.6, +7.6 %), clean stage 7.5 / 8.0 / 7.2 vs 8.0 / 9.2 / 7.9 s: about +1 s for the extra neighbour passes. 30-scene label-isolation total: 231.9 s (base, idle) -> 241.5 s and 249.1 s (two runs of the new code, +4.1 % / +7.4 %), limit +15 %. |
| M3 (low) | report said three tests were guards that fail on the old code | **holds** | table in section 5 corrected. |
| M4 (low) | a skipped correction leaves no trace | **holds** | `SolidReport::scan_skips` (scan, reason) and `to_json` `scan_skips`: too few samples (with the count), no observable direction, beyond the rotation / translation / bias caps (with the fitted values), beyond the displacement cap, below the tolerance. Test `scans_left_alone_are_reported_with_the_reason`. |

Re-measured on `b6d7b72`: 30 scenes failed features 101 -> 84, probes 2149 -> 2279 (as before), no scene worse,
topology identical; `flat_two_pass_tilt` handled (M2 / M4 / M8-edge unchanged), `shell_two_pass` pass_1_only
-0.000, other_passes_only +0.010; fault-free: logs identical, no correction in 7 of 7 scenes; app isolation:
no new failures (5 -> 1, 10 -> 6, 18 -> 10).

## Appendix: `compare.py`

```python
#!/usr/bin/env python3
"""compare.py <base dir> <after dir> [multi|all|scene,scene]  -- Make Solid metrics before/after."""
import json, os, sys
B, A = (os.path.expanduser(p) for p in sys.argv[1:3])
sel = sys.argv[3] if len(sys.argv) > 3 else "multi"
MULTI = ["flat_two_pass_offset", "flat_two_pass_tilt", "shell_two_pass", "box_edges", "flat_vents", "plate_screws_bosses_ribs", "perforated_grille"]

def load(d, s):
    p = os.path.join(d, s, "eval.json")
    if not os.path.exists(p): return None
    j = json.load(open(p))
    ev = [e for e in j["evals"] if e.get("mesh") == "solid"]
    return (j, ev[0]) if ev else (j, None)

def nfail(ev): return sum(1 for f in ev["features"] if f["fails"])
def topo(ev):
    t = ev["topology"]; return (t["watertight"], t["components"], t["genus"])
scenes = sorted(s for s in os.listdir(A) if os.path.isdir(os.path.join(A, s)) and os.path.exists(os.path.join(A, s, "eval.json")))
if sel == "multi": scenes = [s for s in scenes if s in MULTI]
elif sel != "all": scenes = [s for s in scenes if any(k in s for k in sel.split(","))]
tb = ta = 0.0; regress = []
print(f"{'scene':34} {'fails':>9} {'probes':>9} {'topo same':>9} {'solid s':>13}")
for s in scenes:
    b, a = load(B, s), load(A, s)
    if not b or not a or not b[1] or not a[1]: print(s, "missing"); continue
    (jb, eb), (ja, ea) = b, a
    sb, sa = jb["solid"]["seconds"], ja["solid"]["seconds"]; tb += sb; ta += sa
    fb, fa, pb, pa = nfail(eb), nfail(ea), eb["probes_passed"], ea["probes_passed"]
    same = topo(eb) == topo(ea)
    flag = ""
    if fa > fb or pa < pb - 1 or not same: flag = "  <-- REGRESSION"; regress.append(s)
    print(f"{s:34} {fb:>4}->{fa:<4} {pb:>4}->{pa:<4} {str(same):>9} {sb:6.1f}->{sa:<6.1f}{flag}")
print(f"total solid seconds {tb:.1f} -> {ta:.1f} ({100*(ta/tb-1):+.1f} %)")
print("regressions:", regress or "none")
# pass offsets and sites for multi-pass scenes
print()
print(f"{'scene':28} {'handled':>9} {'step':>11} {'bias':>11} {'p1 only':>11} {'others only':>13} {'overlap':>11}")
for s in scenes:
    b, a = load(B, s), load(A, s)
    if not b or not a or not b[1] or not a[1]: continue
    po = [x["pass_offset"] for x in (b[1], a[1])]
    if not po[0] or not po[0].get("pass_1_only"): continue
    g = lambda p, k: p[k]["mean_mm"] if p.get(k) and p[k].get("mean_mm") is not None else float("nan")
    def pair(k): return f"{po[0][k]:+.3f}->{po[1][k]:+.3f}" if isinstance(po[0].get(k), (int, float)) and isinstance(po[1].get(k), (int, float)) else "?"
    print(f"{s:28} {str(po[0]['handled'])+'->'+str(po[1]['handled']):>9} {pair('step_mm'):>11} {pair('bias_mm'):>11} {g(po[0],'pass_1_only'):+.3f}->{g(po[1],'pass_1_only'):+.3f} {g(po[0],'other_passes_only'):+.3f}->{g(po[1],'other_passes_only'):+.3f}   {g(po[0],'overlap'):+.3f}->{g(po[1],'overlap'):+.3f}")
print()
print("marker-site centre_dev_mm (features with fails or changed by > 0.02 mm), before -> after:")
for s in scenes:
    b, a = load(B, s), load(A, s)
    if not b or not a or not b[1] or not a[1]: continue
    fb = {f["id"]: f for f in b[1]["features"]}
    for f in a[1]["features"]:
        o = fb.get(f["id"])
        if not o: continue
        cb, ca = o["metrics"].get("centre_dev_mm"), f["metrics"].get("centre_dev_mm")
        ch = cb is not None and ca is not None and abs(ca - cb) > 0.02
        if o["fails"] != f["fails"] or ch:
            print(f"  {s:28} {f['id']:8} centre_dev {cb}->{ca}  fails {o['fails']}->{f['fails']}")
```
