# AI mask tracking: review fixes (2026-12-08)

Branch `agent/j-20261208-110654-8e55` (agent pool job j-20261208-110654-8e55), on top of `agent/night-1207`
(`b62bc5f`). Commits: `fee9578` (findings 1-4, 6, 7), `7684614` (age-0 erosion, measurements),
`f4b4428`, `e3aaf1e` (tests, measurements), `6bbd6ef` (app test for Continue Pass), this report.

Each of the seven review findings of `2026-12-07-ai-mask-tracking.md` was checked against the code first
and an attempt was made to refute it. All held in some form. Tests that fail on the old code were written
for 1, 2, 3, 6 and 7 (the old behaviour was put back temporarily to see them fail); 4 has a unit test for
the skip and a measurement; 5 is this report.

## 1. Verdicts

| # | Finding | Verdict | Evidence |
|---|---|---|---|
| 1 | Automatic can switch back from Object to Scene after the object moved | **Held, partly fixed** (corrected after the code review, see "Review fixes"): fixed once a frame was fused on the object, **not** when the detector itself has to make the first switch Scene → Object on a hand-turned object (section 4). A pass that has fused one frame on the Object basis stays there: `worker::track_basis_after(model, frame)` is `Object` as soon as one frame was fused on the object, and whatever the choice (Automatic or Scanner moves) is afterwards, the worker keeps registering the cut (`pinned`). The detector no longer votes Scene on such a pass. | worker test `a_pass_that_fused_a_frame_on_the_object_stays_on_it_whatever_the_choice_is_after` (old: switches to Scene and loses the model); truth-harness test `a_pass_that_moved_onto_a_hand_turned_object_stays_on_it_when_the_scanner_moves_again` |
| 2 | The model basis lives in the worker; Continue Pass and reopened passes lose it | **Held, fixed.** `ScanUpdate.track_basis` tells the app what the pass's model was made on; it is stored in `PassMeta.track_basis` and saved as the optional `track_basis` field of the pass record (old files have none; old programs ignore it). `PassMeta::model_basis()` falls back to folding the recorded gate events when the field is missing (`Legacy` gives `None`). Continue Pass hands it to `worker::scan_worker_in(.., model_basis)`. | project test `the_basis_a_pass_was_tracked_on_is_saved_and_old_files_have_none`; truth test `a_continued_pass_keeps_the_basis_its_model_was_made_on` (old: the second session starts on Scene); app test `continuing_a_pass_tracked_on_the_object_keeps_it_on_the_object_also_after_reopening` (capture, Continue, save, reopen, Continue again; with `model_basis = None` in the Continue path the second session logs `[Scene x5]`) |
| 3 | The detector compares across track-only gaps | **Held, fixed.** `SceneDetector::observe(frame_index, scene, object)` works on the frames' own indices: a gap under 5 frames since the last comparison returns early; over 10 frames (several track-only or held frames) the stored reference is dropped and the frame becomes the new reference; a frame with too little object to compare is retried after 5 frames, not at every frame. `forget()` on a held frame. | scene_basis tests `frames_are_compared_by_their_index_and_a_gap_starts_a_new_reference`, `a_frame_with_too_little_to_compare_is_not_sampled_again_at_once` |
| 4 | Detector cost in every mode | **Held, fixed; the report's "57 ms inside 66 ms" was wrong, see section 3.** The detector is skipped when it cannot matter (`detector_matters`: Automatic and not pinned, or a fixed choice that could still be switched; on a pinned Object pass it only adopts the basis) and builds clouds only for the reference and compare frames. | `detector_and_pipeline_cost` (ignored measurement) |
| 5 | Report honesty | **Held; corrected here** (section 2 and 3). Pointer line added atop the old report. | section 2, 3 |
| 6 | The inherited preview lock is stamped with the capture's first frame | **Held, fixed.** A lock clicked in live preview is held as `inherited_lock` and placed on the first frame that has a mask (`resolve_inherited_lock`, in the capture's own frame, at the deepest point of the current mask); with no mask within 30 frames the lock is recorded as clicked, with the click's own frame and time. | truth tests `the_lock_from_live_preview_is_placed_on_the_object_in_the_captures_own_first_frame` (old: the click lands on the table once the view moved), `a_lock_without_a_mask_in_the_capture_is_recorded_as_it_was_clicked`, `the_deepest_point_of_a_mask_is_inside_it_also_when_the_centre_is_not` |
| 7 | `ReplayFrames::All` falls back to the Object basis for frames without a gate | **Held, fixed.** The replay gives a frame without a recorded gate the latest gate's basis (`ReplaySessionMasks::basis_at`) and the age-based erosion (the warped mask, `age_erode_radius`). | `replaying_all_frames_gives_a_frame_without_a_gate_the_basis_and_erosion_of_the_pass` (old: Object basis) |

## 2. Measurements for finding 5 (simulator, truth masks, release, Xeon sandbox with 6 cores)

All from `cargo test --release -p scancraft live_ai_truth -- --ignored --nocapture leak_by_cause`
(`LEAK_LAGS` selects lags) at `6bbd6ef`. Automatic, Scanner moves on every handheld scene; 48 rows;
*edge erosion* off = no erosion at any age, on = shipped (2 px at age 0, growing with the age).

**Target met or missed.** The old report states no number; the reading used here is "at most 1 % of the
fused points off the object" (3 mm tolerance):

| | rows over 1 % | which |
|---|---|---|
| before (erosion off, the old code) | 8 of 48 | lag 0: Vase still 3 px 1.48, Vase orbit 3 px 1.66, Canister orbit 3 px 2.07, Block orbit 3 px 1.91, POP 4 Canister 0 px 1.11 and 3 px 2.41, POP 4 Block 3 px 2.31; lag 2: Vase still 3 px 1.48 |
| after (erosion on) | 2 of 48 | Canister orbit lag 0 3 px 1.21, POP 4 Canister lag 0 3 px 1.39 |

The aligned frames and the pose errors do not change with the erosion (the tracker does not see the mask
edge in the Scene basis): the leak is the only thing it moves. The Vase orbit at lag 0 / 3 px goes from
1.66 % to 0.77 %, the Block from 1.91 % to 0.45 %, the lag 0 / 0 px rows from 0.2-1.1 % to 0.05-0.74 %.

**Attribution (the old report credited warp, occlusion check and erosion together).** The occlusion check
runs only when a relative pose is given, that is for lag >= 1; at lag 0 it does nothing. The rows say:

* lag 0, edge 0: the leak (0.2-1.1 %) is the colour/depth parallax rim, nothing the occlusion check
  touches; only the edge erosion reduces it (to 0.05-0.74 %).
* lag 2, edge 0, erosion off: 0.00-0.06 % (one row 0.47 %, Vase still): the occlusion check alone is enough.
* lag 2, edge 3 px: erosion off 0.08-1.48 %, on 0.00-0.37 %: with an edge error the erosion carries it.

So the old "0.00 to 0.3 % once the mask is a frame old" holds only with the erosion (which then existed
only for age >= 1); an edge error of 3 px at lag 2 without it leaves up to 1.5 %.

**The tracker without the AI** (every frame whole, nothing masked), per handheld scene:

| scene | aligned | pose err mean / max mm | rot max deg |
|---|---|---|---|
| handheld still | 45/45 | 0.00 / 0.00 | 0.00 |
| handheld orbit 15 fps | 60/60 | 0.06 / 0.08 | 0.04 |
| handheld orbit 6.5 fps (POP 4) | 40/40 | 0.06 / 0.11 | 0.04 |

These are the numbers every "after (Automatic)" row of the old table repeats (0.06 / 0.08, 0.06 / 0.11):
the Scene basis tracks exactly as the unmasked tracker does. The old table's "after" column therefore
shows the tracker's own noise floor, not an effect of the AI; the AI only decides what is fused.

**Age-0 erosion (the optional point).** Adopted: `AGE0_ERODE_PX = 2` (`live_ai.rs`), applied to a mask that
answers its own frame. The checkbox label "Trim mask edge when lagging" (`ui_ai.rs`) is now wrong in that
it also trims at lag 0; I changed only the tooltip of Scanner moves, not the label (the AI status rows
are out of scope; changed in the review fixes). Cost of the 2 px: a mask that is exactly right loses a 2 px rim of the object
(about 1-2 mm at the working distance). Measured in "Review fixes" below: 4.5-8.7 % of the keyframe points and up to 17 % of the merged cloud.
The checkbox label is now "Trim mask edge" (was "... when lagging") with a tooltip that says so.

## 3. Detector cost (finding 4), corrected

Old report: "comparison frame 57 ms (sampling and both ICPs) ... inside the 66 ms budget". That measured
the detector alone on one frame. Run together with the frame's own processing:

`cargo test --release -p scancraft scene_basis::tests::detector_and_pipeline_cost -- --ignored --nocapture`
(`6bbd6ef`):

| | observe | process (track + fuse) | together |
|---|---|---|---|
| detector working frame (the 5th) | 53.6 ms | 40.4 ms | 94.1 ms, max 123.5 ms |
| other frames | 0.000 ms | 46.5 ms | 46.5 ms |
| mean per frame | 11.8 ms | 45.2 ms | 57.0 ms (a fixed choice: 45.2 ms) |

So at 15 fps (66 ms) every fifth frame costs 94-124 ms and is late; the mean (57 ms) is inside the budget
only because four frames in five are cheap. At 15 fps that is one late frame in five. On a faster machine
the factor is the same. A fixed choice (Object pinned, or Scanner moves chosen and the detector off) pays
nothing for the detector, which is what the skip does. The cost of the sampling is not removed for
Automatic; running it on a second thread was not tried.

## 4. Open: Automatic cannot follow a hand-turned object

New simulator scenes (`MockMotion.hand_turn`, a window of frames in which the object is turned by hand at
1.2 deg per frame on a static table and wall; 85 frames, frames 10-40). `hand_turned_object`:

| run | Block aligned | Vase aligned | notes |
|---|---|---|---|
| Automatic from the start | 26/85, none after frame 45 | 85/85 but 119 mm mean error | the detector switches the Block after 14-21 deg of turn, then tracking is lost; the Vase shows no motion in depth at all (section 6 of the old report) and stays on Scene |
| Scanner moves, then Object moves at frame 10 | 85/85 | 85/85 | the user's choice works (needs the 2 px age-0 erosion) |
| ... and Automatic again at frame 41 | 85/85 | 85/85 | finding 1's pin: it stays on the object |

The "pose err" of the object runs (13.9-17.4 mm Block, 45-66 mm Vase) compares the tracked pose with the
scanner's pose in the world; a tracker that follows the turned object has legitimately moved with it.

Not fixed: the transition made *by the detector* from Scene to Object on an object turned by hand. The
whole-frame model (with the table and wall) and registration of the object alone conflict at the switch
frame. A way out needs the slam/pipeline side (accumulate the object-versus-scene pose at the switch and hand
it to the tracker as a hint, or rebase the model on the object), which is outside this job's files.
Tried and removed: holding fusion while object motion is suspected ("suspicion hold"): fused points
80854 vs 80854, model 6893 vs 6893, no measurable change.

## 5. Other notes

* `crates/scancraft-driver/src/mock.rs` got an additive `MockMotion.hand_turn: Option<(u64, u64)>`
  (simulator only), outside the stated file list; needed for the hand-turn scenes.
* Not done: replay exactness across a continued or reopened pass (a multi-session `save_pass` in the
  truth harness); the app test covers the basis across Continue / save / reopen, not the replay.
* Project files stay compatible: `track_basis` is optional; a file without it falls back to the gate log.

## 6. How to rerun

```
cargo test --release -p scancraft scene_basis live_ai_truth worker:: live_ai replay
cargo test --release -p scancraft continuing_a_pass_tracked
cargo test --release -p scancraft live_ai_truth -- --ignored --nocapture leak_by_cause     # about 3.5 min
cargo test --release -p scancraft live_ai_truth -- --ignored --nocapture hand_turned_object # about 50 s
cargo test --release -p scancraft scene_basis -- --ignored --nocapture detector_and_pipeline_cost
```

## 7. Review fixes (code review of the branch, 2026-12-08)

The reviewer found three issues; each was checked against the code first.

**1. (medium) Finding 1 only partly fixed - holds.** The review is right: the pin helps only after a frame
was fused on the Object basis; the truth tests that pass are driven by the *user* choosing Object moves at
frame 10 (the first turned frame, so there is no offset to bridge). Automatic on the same scene still loses
the Block (26 of 85 aligned, none after frame 45; rerun in this round at the same numbers) and the Vase stays
on Scene (119 mm mean). The ~10 frames fused on the scene basis while the object was already turning (the
smear) were not measured or discarded either. What was done:

* The verdict table says "partly fixed" and section 4 stays the description of what is open.
* Tried: switching on the first piece of evidence (`SWITCH_TO_OBJECT` 2 -> 1, i.e. after about one
  comparison, a smaller turn): worse (Block 11 of 85, tracking lost after 2 aligned frames of the turn). So
  the failure is not only the size of the turn at the switch: a registration of the object's cut against a
  model that also holds the table and wall fails already at a few degrees. Reverted.
* A real fix needs the tracker side (a pose hint accumulated from the detector's object motion, or the
  model rebased on the object at the switch, and the same recorded for the replay): outside this job's files.
* New ignored test `live_ai_truth::tests::automatic_follows_a_hand_turned_object` is the failing test of
  the detector path (Automatic, nobody chooses anything): it fails now with the numbers above and is the one
  a fix has to turn green. The stale doc comment of `hand_turned_object` (it said the user's choice loses
  tracking too) is corrected.

**2. (low) Age-0 erosion cost unmeasured - holds, measured.** `erosion_cost` (new ignored measurement,
`cargo test --release -p scancraft live_ai_truth -- --ignored --nocapture erosion_cost`, 56 s) compares the
fused points on the object with the erosion off and on, a mask that is exactly right (lag 0, no edge error,
Scanner moves on handheld scenes, Object moves on the turntable):

| scene | object | on-object keyframe points off / on | merged cloud off / on |
|---|---|---|---|
| handheld still | Vase | 28638 / 27282 (-4.7 %) | 16400 / 15480 (-5.6 %) |
| handheld orbit 15 fps | Vase | 1725958 / 1642214 (-4.9 %) | 32456 / 26833 (-17.3 %) |
| handheld orbit 15 fps | Canister | 917365 / 858668 (-6.4 %) | 20649 / 17463 (-15.4 %) |
| handheld orbit 15 fps | Block | 511930 / 472930 (-7.6 %) | 8824 / 7720 (-12.5 %) |
| handheld orbit 6.5 fps (POP 4) | Canister | 626621 / 587488 (-6.2 %) | 19423 / 16143 (-16.9 %) |
| handheld orbit 6.5 fps (POP 4) | Block | 313524 / 286119 (-8.7 %) | 8180 / 7130 (-12.8 %) |
| turntable 15 fps | Vase | 1035439 / 988435 (-4.5 %) | 27092 / 25489 (-5.9 %) |
| turntable 15 fps | Canister | 305255 / 287523 (-5.8 %) | 13173 / 12080 (-8.3 %) |
| turntable 15 fps | Block | 413134 / 391523 (-5.2 %) | 9318 / 8995 (-3.5 %) |

Aligned frames are the same with and without it. So the default change costs 4.5-8.7 % of the keyframe
points (a thin rim; the merged cloud, which also counts what other views add, shows 3.5-17 %) against the
leak it stops (8 of 48 rows over 1 % off-object before, 2 after). Kept as the default because points off the
object are what the user cannot see and cannot easily remove; the cost is visible and the checkbox turns the
whole erosion off. Label and tooltip are renamed ("Trim mask edge"; the tooltip names the 2 px and the
cost). Not measured: whether the lost rim matters for meshing.

**3. (low) Last commit authored `agent-pool` - holds, cannot be changed.** `9786842` was committed with the
sandbox's default identity and is already pushed; rewriting it needs a force-push, which the rules forbid.
The commits of this round use the AGENTS.md author. Left as is; squash on merge into `dev` as usual.
