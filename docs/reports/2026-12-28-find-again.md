# Finding known print after loss

## Acceptance rule frozen before measurement

Third pattern chosen in advance, `300:24:300`.

1. The ten recordings without a dark stretch: every pose as before, to the last digit (they are never lost).
2. Dark stretches `150:60:400`, `150:6:250` and one more pattern of your choice, fixed in advance, on C2, C3, C60, XC, XCs, the controller with the shape rule off too:
   - no placed picture more than 3 degrees or 5 mm further from the stickers than the same picture in the run without a dark stretch;
   - back within 15 pictures from the moment the part again shows a side within 10 degrees of a stored view, in at least 8 of 10 losses.
3. While lost at most 50 ms per picture (95 %), on this laptop.
4. A test in the simulator for each: comes back after a dark stretch; does not come back wrongly on a part whose print repeats (build that scene); Pause and Resume.

If it cannot be reached, say how far it gets and why. Do not change the rule after a number is known.

## What was measured

The gate was committed in b824f291. The final experiment uses 713d9e92, including the shape changes in 0600a388. Add `find-again` to `--colour-geometry anchor,edge,joint,shape-fallback,shape-until-led,return-confirm`. Capture version selection is unchanged. The replay-only blackout, archive logging and controller shape switch were removed before testing and are absent from this branch.

While tracking, keep depth-backed views from accepted poses at the existing 8 degree or 25 mm spacing (limit 400). On loss or resume, keep the recent five in contention and try up to six archived views per picture. A descriptor histogram ranks two views, the best one's neighbours offer other angles, and a rotating pair eventually covers the store. Only queries with depth compete during retrieval. Near ties that map enough of the same features to conflicting surfaces veto the proposal. This only detects conflicts among views actually compared. A repeated design whose other copy was never seen remains a risk.

The joint fit still has to support a return on two agreeing pictures with moving print. The search neither supplies a motion-based pose nor permits motion following to confirm one. A picture without enough observations or a proposal can be dropped before fitting. This stricter check can also lose pictures that the ordinary path would have kept.

## Why C2 failed

Picture numbers start at zero. The sticker angle advanced 14.57 degrees from 149 to 210, the first clear picture. The last archived view was even farther away, 18.24 degrees at picture 135. The eight views before the loss came from pictures 0, 19, 38, 57, 76, 96, 115 and 135.

A separate probe measured ordinary mutual descriptor matching against the same five recent views. Here are counts for the newest one, with 51 stored features.

| Picture | Detected | With depth | Mutual before filters | Hamming limit alone | Ratio alone | Both | Both and depth |
|---|---:|---:|---:|---:|---:|---:|---:|
|149|565|54|32|31|22|22|20|
|210|551|68|24|20|9|9|2|
|211|550|67|23|18|5|5|1|

Detection survived the gap. Many image features lacked usable depth. The ratio check rejected more matches than the Hamming limit, and at 210 only two of the nine survivors had depth. Across all five views the counts with depth were 2, 2, 3, 1, 2 at 210 and 1, 6, 1, 1, 2 at 211. These counts can overlap. Even their sums fall short of the 20-inlier pose minimum. This measures where support disappeared. It does not identify a physical cause for each missing depth or changed descriptor.

Restricting competition to depth-backed features during search still left C2 short. After just six black pictures, the nearest archived side was 5.23 degrees away at 156. Joint support at 156–158 was 22, 22, 21 against a minimum of 25. No later pair brought it back.

## Replay results

**Keep the option off for version 4.** Accuracy and the simulator checks passed. Timely recovery and processing time failed. Of 24 eligible losses, 9 returned on time (37.5%, target 80%). This includes one ordinary shape recovery on XCs. Excluding that case leaves 8 of 23. Across 9,683 lost pictures the 95th percentile was 52.0 ms.

### Uninterrupted passes

Compared the exported frame, device time, state, quaternion, translation and keyframe fields as strings with the option off and on. All 11,943 rows matched at replay output precision.

| Pass | Pictures | Differences | Lost |
|---|---:|---:|---:|
|C2|1211|0|0|
|C3|859|0|0|
|C60|892|0|0|
|XC|1087|0|0|
|XCs|1298|0|0|
|F2|1320|0|0|
|F3|1037|0|0|
|F75|1211|0|0|
|XF|1353|0|0|
|XFs|1675|0|0|

### Blacked-out colour

A = `150:60:400`, B = `150:6:250`, C = `300:24:300`. Off disables the controller's shape handover. All rows use find-again. Compare each placed picture at its device timestamp to the uninterrupted pass with ordinary settings. Use interpolated sticker rotation, the fitted axis and 12 reference points at 60 mm radius at heights 15 and 75 mm. Use the clean run's median reference positions and rotation for both runs, with no reset after a loss. The two maxima are increases in angular error and mean point distance over the corresponding clean picture. **Zero of 13,513 placed pictures exceeded either limit.** Zero increases can reflect losing the entire remaining pass.

Count one episode per contiguous loss. Start the clock at the first unblackened picture within 10 degrees (wrapped sticker angle) of any view stored before the loss, including the return picture. This is an angular proxy for visibility. Delays count processed pictures from there. A miss lasted to the end. A dash means no loss. Four episodes had no such opportunity before return or end, marked outside and excluded from the timing fraction. On C60 pattern C the first episode ended before eligibility. The other three outside episodes never returned.

| Pass | Pattern | Lost | Max extra ° | Max extra mm | On time / eligible | Delays | Lost p95 ms | Colour estimate p95 ms |
|---|---|---:|---:|---:|---:|---|---:|---:|
|C2|A|1061|0.0|0.0|0/0|outside|43.4|9.71|
|C2|B|1061|0.0|0.0|0/1|miss|43.3|9.83|
|C2|C|906|0.35|0.254|0/0|outside|43.8|9.84|
|C3|A|590|1.774|1.907|1/2|1, miss|45.61|9.81|
|C3|B|491|1.774|1.907|0/2|280, miss|48.55|9.94|
|C3|C|205|1.511|1.816|1/2|50, 3|56.5|11.23|
|C60|A|737|0.176|0.555|0/0|outside|44.12|9.23|
|C60|B|6|0.373|0.555|3/3|1, 1, 1|46.88|10.56|
|C60|C|312|0.384|0.408|0/1|outside, miss|44.44|9.32|
|XC|A|0|0.993|0.722|0/0|-|-|-|
|XC off|A|856|0.825|0.54|0/1|564|56.02|11.57|
|XC|B|0|0.773|0.461|0/0|-|-|-|
|XC off|B|257|0.844|0.696|1/4|1, 144, 34, 62|65.18|12.11|
|XC|C|0|1.091|0.891|0/0|-|-|-|
|XC off|C|609|0.951|0.667|0/2|103, 343|73.9|11.68|
|XCs|A|0|0.92|0.867|0/0|-|-|-|
|XCs off|A|1080|0.09|0.229|0/1|38|46.6|11.16|
|XCs|B|0|0.572|0.592|0/0|-|-|-|
|XCs off|B|584|0.583|0.587|2/3|1, 1, 579|56.78|12.81|
|XCs|C|4|0.702|0.605|1/1|4|62.34|13.29|
|XCs off|C|924|0.153|0.183|0/1|901|49.47|12.57|

The controller mostly continued on shape. With shape disabled, XC pattern A first saw an eligible side at 447 but returned at 1011, still about two turns after loss. C3 pattern B had strong-looking support again at the end (49 and 52 on the last two pictures), but the proposals were near identity and the joint fit dropped them. Counts alone cannot establish a moving match. I did not isolate every joint rejection. Reducing the support floor on the strength of C2 alone would risk false returns.

Times use replay `proc_ms` and `color_estimate_ms` on lost rows only, measured serially at low priority on the shared laptop. Six runs exceeded 50 ms at p95. Colour estimation alone stayed under 14 ms at p95 in every run. These figures include replay instrumentation. They do not measure live latency or isolate other laptop load.

## Tests and limits

`cargo test --release --no-fail-fast -p scancraft-color -p scancraft-slam -p scancraft-pipeline -- --skip discovery` passed (515 passed, 35 ignored). The three new simulator cases jump back to an early view after the object turns. On the unique vase, both three black pictures and Pause/Resume gave 48 placements before the jump, four of 17 afterwards and at most 0.615 degrees angular error. With two copies of the print 180 degrees apart, 152 pictures were placed before the jump and none afterwards. Worst placed error was 1.561 degrees. This demonstrates refusal in that scene only. There was no live scan, physical pause test or ground truth for unseen repeated motifs.

**Decision for the owner** — Keep find-again experimental and leave capture version 4 unchanged? I recommend yes.
