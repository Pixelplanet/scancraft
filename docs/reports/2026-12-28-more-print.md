# More print on turntable passes in Color

## Acceptance rule frozen before measurement

Baseline = `anchor,edge,joint,shape-fallback,shape-until-led,return-confirm` on the same commit.

1. The five Color recordings without a dark stretch: none loses a picture; the 95 % position error against the stickers falls by at least 15 % in the mean of the five and grows by more than 0.2 mm on none. Now: C2 2.34, C3 2.07, C60 0.61, XC 1.97,
   XCs 1.60 mm.
2. The 5 % lowest number of matches behind the pose is at least 1.5 times today's on four of the five.
3. With `find-again` too, your three dark patterns on C2, C3, C60, XC, XCs, the controller also with the shape rule off: no placed picture more than 3 degrees or 5 mm further from the stickers than the same picture in the run without a dark stretch.
   How many of the 24 losses come back in time (15 pictures, 9 before) is reported, not a condition.
4. Time: `color_ms` plus `proc_ms` grow by at most 6 ms per picture (95 %) against the baseline measured in the same hour, one replay at a time.
5. Tests in the simulator: more matches and no worse pose on the vase; no wrong place on the part with repeating print (your scene); one test that a handheld pass finds the same features as before.

If it cannot be reached, say how far it gets and why. Do not change the rule after a number is known. Recordings where every number is better by chance do not exist: also report the medians and the largest errors.

## First probe

The rule was committed in 8715f711 before the probe. On the find-again base with recovery off, the only change was the turntable Color detector's maximum. Each cell below gives the fifth percentile and median of `joint_colour_support` over all processed pictures, including the first. The 1,200 column comes from the earlier uninterrupted baseline. All ten higher-budget replays lost zero pictures.

| Pass | 1,200 | 2,400 | 4,800 |
|---|---:|---:|---:|
| C2 | 35 / 56 | 65 / 93 | 88 / 162 |
| C3 | 33 / 56 | 60 / 90 | 80 / 161 |
| C60 | 34 / 46.5 | 56.55 / 78 | 76 / 95.5 |
| XC | 18 / 29 | 36 / 57 | 62 / 83 |
| XCs | 23 / 36 | 47 / 66 | 73 / 93 |

Both budgets cleared the 30% median improvement on all five. At 2,400 the smallest median improvement was 61% (C3, rounded). Changing the number of corners alone also raised the low end above 1.5 times baseline on all five. These are matches supporting a fitted pose. The stickers independently measure pose accuracy.

## Choosing the implementation

More support did not guarantee lower drift. The table gives median / p95 / maximum position error in mm against the stickers. The probe changed only the corner cap. The last column also doubled the threshold for refreshing views and matched every other recent view, still at most five.

| Pass | Probe 2,400 | Probe 4,800 | Wider view spacing |
|---|---|---|---|
|C2|0.943 / 3.149 / 3.402|1.131 / 3.611 / 3.944|0.661 / 2.612 / 2.824|
|C3|2.930 / 5.169 / 5.888|2.632 / 4.559 / 4.944|3.215 / 5.337 / 5.628|
|C60|0.308 / 0.529 / 0.640|0.353 / 0.765 / 0.916|0.353 / 0.568 / 0.989|
|XC|0.872 / 2.003 / 2.465|0.920 / 2.151 / 3.199|0.833 / 2.022 / 2.578|
|XCs|0.789 / 1.889 / 2.130|0.706 / 1.251 / 1.483|0.521 / 1.361 / 1.685|

On C3 the number of views added or forced fell from 487 to 276 at 2,400. More frames reached the 80-inlier level at which a close view can be skipped. Doubling that threshold with the budget partly recovered accuracy. Wider spacing made C3 worse again. I also tried 16, 20 and 24 pixel tiles on C2 and C3. C3's p95 was 4.576, 3.073 and 4.089 mm respectively (caps 2,560, 2,400, 2,400), and 4.231 mm with 16 pixels and 1,920. None beat the baseline. The experiments show sensitivity to which observations carry the pose forward. They do not establish which individual landmarks cause the drift.

The retained experiment adds `more-print` to the baseline switches on dense turntable Color only. It keeps the 32 pixel grid and doubles both the corner budget and the keyframe refresh threshold. The same observations feed stored views and retrieval. Matching and pose acceptance thresholds are unchanged. Object masks and capture volumes keep their existing detector. The NoSupport distant background split alone is not an object mask. Capture versions and shape rules are unchanged.

## Paired uninterrupted replays

One release binary, option off then on per recording. Support is p5 / median. Errors are median / p95 / max from the sticker reference at device time using the same 12-point method as the find-again report.

| Pass | Option | Lost | Support | Position mm | Rotation degrees |
|---|---|---:|---|---|---|
|C2|off|0|35.000 / 56.000|0.549 / 2.344 / 2.791|0.436 / 2.014 / 2.370|
|C2|on|0|64.000 / 107.000|0.735 / 2.988 / 3.380|0.640 / 2.575 / 2.883|
|C3|off|0|33.000 / 56.000|1.308 / 2.069 / 2.428|1.168 / 1.859 / 2.210|
|C3|on|0|59.900 / 109.000|2.397 / 4.180 / 4.403|2.147 / 3.743 / 3.925|
|C60|off|0|34.000 / 46.500|0.415 / 0.613 / 0.819|0.322 / 0.621 / 0.744|
|C60|on|0|56.000 / 79.000|0.404 / 0.576 / 0.774|0.305 / 0.595 / 0.778|
|XC|off|0|18.000 / 29.000|0.891 / 1.973 / 2.678|0.755 / 1.358 / 1.853|
|XC|on|0|36.000 / 57.000|0.971 / 2.272 / 2.768|0.595 / 1.453 / 1.990|
|XCs|off|0|23.000 / 36.000|0.663 / 1.601 / 1.982|0.643 / 1.294 / 1.457|
|XCs|on|0|46.000 / 66.000|0.615 / 1.911 / 2.172|0.608 / 1.535 / 1.688|

Mean p95 went from 1.720 to 2.385 mm (+38.7%).

### Time in ms

In the replay CSV, `color_ms` is the paired camera timestamp (see `scancraft-io/src/capture.rs`). It is identical picture by picture, so the p95 of the paired change in the requested sum equals the p95 change in processing time. The simulator calls `color_estimate_ms` colour time. That work is inside processing time. The last two columns also show the sum under that interpretation, counting it twice. Each pair is off / on. Deltas are percentiles of per-picture differences.

| Pass | Processing p95 | Paired delta p95 | Estimate p95 | Processing + estimate p95 | Paired sum delta p95 |
|---|---:|---:|---:|---:|---:|
|C2|51.1 / 56.45|10.0|11.87 / 15.8|62.58 / 72.21|14.63|
|C3|54.8 / 59.4|9.0|12.48 / 16.45|66.4 / 74.87|13.38|
|C60|53.4 / 55.74|8.2|12.31 / 14.64|65.08 / 70.03|11.16|
|XC|58.2 / 65.3|11.97|12.32 / 16.55|69.96 / 81.11|17.1|
|XCs|58.61 / 59.11|10.1|13.34 / 16.42|71.14 / 75.11|14.7|

## Interrupted passes with find-again

A = `150:60:400`, B = `150:6:250`, C = `300:24:300`. Off disables shape handover for the controller. Compare each placed picture at the same timestamp against the uninterrupted more-print run, keeping the clean median sticker reference fixed throughout. The maxima are increases over that picture's clean error. Bad counts pictures over either limit.

The **original** column uses the previous report's 24 first eligible pictures as fixed checkpoints. Count a hit if placed at that picture or within 15 pictures, including cases already back or never lost. The **new** column scores the actual episodes this time, from the first clear picture within 10 degrees of a pre-loss archived view up to and including return. Episodes without that opportunity are outside this second denominator. A 0/0 gives no evidence of a timely return.

| Pass | Pattern | Lost | Extra degrees | Extra mm | Bad | Original | New |
|---|---|---:|---:|---:|---:|---:|---:|
|C2|A|1061|0.0|0.0|0|0/0|0/0|
|C2|B|18|0.552|0.545|0|1/1|5/5|
|C2|C|74|0.648|0.709|0|0/0|2/2|
|C3|A|540|3.289|3.638|47|2/2|0/0|
|C3|B|17|0.624|0.73|0|2/2|2/2|
|C3|C|45|1.423|1.794|0|2/2|1/1|
|C60|A|737|0.19|1.512|0|0/0|0/0|
|C60|B|6|0.586|1.512|0|3/3|3/3|
|C60|C|40|0.638|0.72|0|1/1|1/1|
|XC|A|2|2.158|1.986|0|0/0|1/1|
|XC off|A|691|1.346|1.736|0|1/1|3/3|
|XC|B|0|0.915|1.149|0|0/0|0/0|
|XC off|B|68|1.269|1.579|0|3/4|3/4|
|XC|C|1|1.308|1.601|0|0/0|1/1|
|XC off|C|216|1.269|1.838|0|1/2|2/3|
|XCs|A|3|0.614|0.621|0|0/0|2/2|
|XCs off|A|1060|0.095|0.246|0|0/1|0/1|
|XCs|B|0|0.413|0.572|0|0/0|0/0|
|XCs off|B|14|0.432|0.465|0|3/3|5/5|
|XCs|C|0|0.594|0.685|0|1/1|0/0|
|XCs off|C|647|0.155|0.175|0|1/1|1/2|

At the old checkpoints, 21 of 24 were placed in time (previously 9). On the new episodes the count was 32 of 36. There were 5,240 lost pictures across the matrix, previously 9,683. The smaller total hides a safety failure on C3 pattern A.

C3 returned at processed picture 429, six pictures before the old checkpoint. Of pictures 429 through 476, 47 exceeded the 3 degree limit. The maximum extra error was 3.289 degrees at 440. The second return was at 816. The 21 timely placements count speed only, including the unsafe first return. The second metric also excludes returns before the new archive's 10 degree window, including both C3 pattern A returns.

## Tests and decision

Release tests at d458e479 ran with `cargo test --release --no-fail-fast -p scancraft-pipeline -p scancraft-color -- --skip discovery`. 265 passed, 25 ignored, zero failed. The 48-picture simulated vase improved from 178 to 212 median supporting matches and from 0.156 to 0.103 degrees RMS rotation error. On the repeated design the tracker placed 152 pictures before the interruption and none afterwards (max placed error 1.168 degrees). The handheld test compared the complete feature vectors of one simulated picture. The simulator did not predict the C3 failure.

All paired timing runs started within 36 minutes, one at a time at low priority. A reservation separated the C2 runs by about 25 minutes. An earlier test build stopped when the app opened. No live scanner test was performed and unrelated laptop load was not isolated. The replay-only blackout, archive logging and shape switch were removed before the release suite.

**Keep more-print disabled for capture version 4? Yes.** No uninterrupted frames were lost and p5 support cleared 1.5 times baseline on all five. But four p95 errors grew by more than 0.2 mm, the interrupted C3 run breached the safety limit, and the p95 paired cost exceeded 6 ms on every pass. More observations helped reacquisition without providing enough independent evidence for safe placement.
