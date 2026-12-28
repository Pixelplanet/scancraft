# Live AI mask: three faults in replay and Track Again, fixed (2026-12-28)

Reviewer findings of 2026-12-28 against the live AI mask line, each proven with a test.
Branch `agent/j-20261228-065450-9175`. No graphics card, no scanner, no Windows window here:
everything is simulator and stand-in backends.

Checklist:

- [x] 1a. Device time with the gate: the file format does not allow it (reason below), format left unchanged
- [x] 1b. Gates placed by counting recorded frames, not by adding counts to milliseconds or interpolating
- [x] 1c. Frames the live scan never looked at are still filled in by Track Again
- [x] 1d. Hybrid HD checked against the same cases
- [x] 2. Pose and depth history keyed by the live frame number, as live
- [x] 3. A lock taken over from the preview waits for its first answer
- [x] End-to-end: uneven frames, object lost mid and end, replayed and tracked again
- [x] `cargo test --release -j 4 -p scancraft-io -p scancraft -- --skip discovery` — app 1211 passed, 0 failed, 41 ignored; scancraft-io 147 passed, 0 failed
- [x] `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` — clean, no errors

## 1. Which recorded frame a gate belongs to

### Cause

`LiveMaskEvent::Gate` records the live frame number, not a device time. The replay placed a gate
by looking the number up in `tracking.csv`; frames the live run held or only steered have no row
there, so the placement fell back to arithmetic on milliseconds: a frame count added to
milliseconds before the first and after the last anchor, and linear interpolation between anchors
in between. On the POP 4's uneven pairs (+56 ms, +255 ms) both are wrong, so a held frame's gate
landed on no frame (Track Again fused it with a stale mask) or on the wrong frame.

### 1a. Device time with the gate — not possible, format unchanged

`live_mask.bin` (SCLMASK v2) is read by a strict reader: unknown tags and versions above 2 are
refused, and an older app that meets a new tag drops the whole mask file rather than the one
event. Storing a device time with each gate would either break older apps reading new recordings
or need a new version that old apps refuse entirely — worse than the bug being fixed. The format
stays as it is; the counting below covers new recordings too, because the recording itself holds
every frame's device time in order.

### 1b. The fix: count the recorded frames between the anchors

`LiveFrameMap` (apps/scancraft/src/replay.rs) now knows two kinds of placement:

- Anchors: pairs of live number and device time from `tracking.csv` rows and mask events, in both
  directions. A gate on an anchor's live number is exact, as before.
- Counting: for a gate no anchor places, the recording's frame times are read once per session
  (headers only, no pictures decoded — measured below). Between two anchors the n-th recorded
  frame is the n-th live number when the counts agree; the same counting works before the first
  and after the last anchor. Where the counts do not agree (a record dropped by a slow disk, a
  frame replaced before it got a number) nothing is certain: the stretch is marked uncertain, its
  gates are never guessed onto a frame, and a frame of that stretch is fused only when every gate
  it could belong to allows it — otherwise it is held.

Tests (apps/scancraft/src/replay.rs, `live_frame_map_tests`):

- `held_and_track_only_gates_are_placed_by_counting_not_by_interpolating` — the reviewer's proof
  turned round: trailing held frames on even stamps and a mid-pass TrackOnly + Hold on +56/+255 ms
  pairs, exact replay and Track Again. Fails on the old code (held frames fused, TrackOnly
  dropped), passes now.
- `counting_places_every_live_number_exactly_and_marks_disagreement_uncertain` — unit test of the
  counting: agreement places every live number exactly; one dropped record makes the stretch
  uncertain and places nothing.
- `a_dropped_record_holds_the_whole_uncertain_stretch` — end to end: a dropped record plus held
  gates in the stretch; the frame is held, not fused with a stale mask. Fails on the old code.
- Cost: `reading_a_recordings_frame_times_is_cheap` prints what the header read costs (see below).

### 1c. Frames the live scan never looked at

A frame with a live number but no gate (a newer frame was already in the worker's slot) is still
filled in by Track Again from a neighbour's mask, as today. **Corrected after the review (see
"After the review" below):** the fill-in is not *unchanged* — the review found that the
live-number keying of section 2 had stopped the mask being *moved* onto such a frame, and the fix
below restores the move (and counts the mask's age). Pinned by
`a_frame_the_live_scan_never_looked_at_is_filled_in_as_before` (the frame is fused) and by
`track_again_moves_a_neighbours_mask_onto_the_frames_the_live_worker_skipped` (the mask is moved).

### 1d. Hybrid HD

Hybrid HD waits for each frame's own answer (`mask_wait.rs`), so the replay fuses a frame only
with its own recorded Masked gate; there is no fill-in from a neighbour's mask and no pose warp in
that branch. Checked against the same cases in `hybrid_hd_fuses_only_frames_with_their_own_mask`:
mid-pass and trailing losses on uneven stamps, exact replay and Track Again. Masked frames always
have tracking rows (anchors), so their gates were never misplaced in the fusing direction; the
counting still makes every gate's placement exact. No fault found in the fusing direction; the
test pins the behaviour.

## 2. Pose and depth history keyed by the live frame number

### Cause

The live worker keys its pose and depth history by the live frame number; the replay keyed them by
device milliseconds. The mask warp extrapolates motion by the ratio of the two keys' distances:
on a +56/+255 ms pair the replay extrapolated 255/56 = 4.55 times as far as live (or 0.22 times),
so a replay moved a lagging mask differently from the live run.

### Fix

The replay keys both histories by the live frame number (`LiveFrameMap::live_of`), the same
numbers the live worker uses; a frame without a live number (an uncertain stretch) adds nothing
rather than a wrong key. Passes recorded earlier replay as they ran: without mask events there is
no live numbering and the histories keep their old keys.

Tests: the end-to-end test below (exact replay against the live rows on uneven stamps with a
lagging mask) fails on the old code and passes now; the focused gate tests above also exercise the
warp path.

## 3. A lock taken over from the preview waits for its first answer

### Cause

A capture that inherits the preview's (or the last pass's) lock started its AI runner with no
pending prompt, so until the first answer arrived the state read "choose an object": Hybrid HD
dropped the first frames as NeedsClick and the card asked for a box although the object was
already locked.

### Fix

`LiveAiRunner::new` sees the inherited lock (`state.holds_lock()`): the runner starts pending and
waiting (`wait_inherited`), so `object_on` answers Wait and `hold_reason` says Locking until the
first answer arrives. A reset or a new box clears it (the card asks again / waits for the new
prompt); an answer that does not find the object says Lost as today, it does not wait for ever.

Tests (apps/scancraft/src/mask_wait.rs): `a_lock_taken_over_from_the_preview_waits_for_its_first_answer`
(waits, then uses the answer; reset and a new box during the wait work) and
`a_taken_over_lock_that_finds_nothing_says_so` (a lost first answer ends the wait as Lost). Both
fail on the old code.

## End to end

`uneven_frames_with_a_lost_object_replay_and_track_again_like_live`
(apps/scancraft/src/live_ai_truth.rs): a simulator pass on the POP 4's +56/+255 ms pairs, the AI
answering 3 frames late, the object lost in the middle (frames 20-26) and at the end (52-60).
Exact replay returns the live rows and poses (< 0.05 mm, < 0.01 deg, same fused points); tracked
again (what Track Again runs: all frames, gates filled in) every frame the live run fused is fused
again and no held or track-only frame gets into the cloud. Fails on the old code.

## Verification: each new test fails on the old code and passes on the new

Run with the fixes reverted (tests kept), then with the fixes, same machine, release build:

| Test | Old code | New code |
| --- | --- | --- |
| `held_and_track_only_gates_are_placed_by_counting_not_by_interpolating` | FAILS: 25 frames fused instead of 15 (the 10 held ones fused with a stale mask) | passes |
| `a_dropped_record_holds_the_whole_uncertain_stretch` | FAILS: the uncertain frame is fused | passes |
| `a_frame_the_live_scan_never_looked_at_is_filled_in_as_before` | passes (guard of 1c, not a fault fix) | passes |
| `hybrid_hd_fuses_only_frames_with_their_own_mask` | passes (no fault in Hybrid's fusing direction, see 1d) | passes |
| `a_lock_taken_over_from_the_preview_waits_for_its_first_answer` | FAILS: the card says NeedsClick instead of Locking, frames dropped | passes |
| `a_taken_over_lock_that_finds_nothing_says_so` | FAILS: the frame is dropped instead of waited for | passes |
| `uneven_frames_with_a_lost_object_replay_and_track_again_like_live` | FAILS: the replay diverges from live (max 0.053 mm / 0.0115 deg against limits 0.05 / 0.01) | passes: max 0.00008 mm / 0.000009 deg, 34 frames fused live and 34 tracked again, 6 held |

## What was not tried

No graphics card (the AI is the truth/stand-in backend), no scanner, no Windows window, no real
POP 4 recording with live masks. The counting argument rests on the recorder writing every packet
before the driver numbers it; a real recording with dropped records is the case to watch.

## Measurement: reading the frame times

`reading_a_recordings_frame_times_is_cheap` (printed with `--nocapture`): the frame times of a
200-frame mock recording, 196.6 MB of records, read in **184 ms** — about 1 GB/s, headers over the
record container, no picture decoded. This is the mock path, which reads the file and then peeks
each record header. **Corrected after the review:** the POP 4 path
(`scancraft-driver-revopoint::offline::recorded_frame_times`) does *not* skip the payloads by
seeking — it reads the whole stream through the record container and unpacks what the in-band
header needs (QuickLZ blocks included), so on a POP 4 recording the read costs a full pass over
the file. It runs once per session that has gates no tracking row places, and — since the fix
below — once per masked session of an all-frames replay (Track Again), which already decodes
every frame anyway.

## After the review

The independent review of `90f92a4c..48991da7` found one HIGH finding, confirmed here by running
base and head and fixed with a test that fails without the fix. Two report errors corrected above
(1c, the frame-time measurement); the review's remaining notes are answered at the end.

### The finding: Track Again cut live-skipped pictures with an old mask that was no longer moved

Confirmed in `apps/scancraft/src/replay.rs`. An all-frames replay (Track Again, Recover) fills in
the frames the live worker skipped — numbered but never processed, so no tracking row and no gate.
Such a frame has no live number: every gate can be an anchor, so `LiveFrameMap::count` was never
called for the session, and a frame dropped before numbering cannot be counted at all. Without a
live number the fill-in computed `rel = None` (the mask lay **unmoved** on the new picture), `age
= 0` (the smallest, 2 px, erosion), and the frame added nothing to the pose history — then fused
the result. The branch's tests missed it: `a_frame_the_live_scan_never_looked_at...` uses a
full-picture mask (moving it changes nothing) and asserts only that the frame is fused, and the
end-to-end test's live run skips no frames.

### The fix (three parts, `replay.rs`)

1. **Count for every masked session of an all-frames replay**, not only when a gate is unplaced.
   A numbered-but-skipped frame then gets its exact live number (the recorded frames between two
   anchors count onto the live numbers exactly while no record was dropped), so its mask warp and
   age are what the live worker would have computed. Exact replay (`ReplayFrames::Logged`) is
   untouched: every frame it processes has a live number already.
2. **A device-time fallback pose history** (`history_ms`, observed alongside the live-keyed one)
   for the frames that still have no live number — dropped before numbering, uncertain stretches,
   the trailing frames past the last gate. Their mask is moved by device time, as before the
   live-number keying. A frame *with* a live number keeps the live-keyed prediction exactly, so an
   exact replay still moves as the live run did.
3. **The mask's age** for a frame without a live number is the count of recorded frames between
   the mask and it (`LiveFrameMap::recorded_between`, exact while no record was dropped) instead
   of 0.

### The test, and the numbers

`track_again_moves_a_neighbours_mask_onto_the_frames_the_live_worker_skipped`
(`live_ai_truth.rs`): a hand-built pass of 60 simulator pictures on an orbit, the live worker
having seen only every 4th (rows, gates and silhouette masks on those alone; the recording holds
every frame), then Track Again with `fill_gates`, scored against the simulator's truth. Three
scenarios: even stamps, the POP 4's +56/+255 ms pairs, and one skipped frame's record lost (the
stretch around it cannot be counted, so its frames take the device-time fallback).

| scenario | off-object points, head (48991da7) | with the fix | of them on neighbouring objects, head → fix |
| --- | --- | --- | --- |
| even stamps | 3341 | 583 | 2009 → 131 |
| uneven (+56/+255 ms) | 3341 | 652 | 2009 → 200 |
| dropped record | not separately measured (the head run fails at the first scenario; same unmoved-mask path) | 584 | 132 |

Of ~1.62 M fused points; tracking itself is unchanged (60/60 frames aligned, worst pose
0.07–0.10 mm from the truth in every scenario). The head numbers reproduce the review's proof
exactly. **The test fails without the fix** (verified by stashing the `replay.rs` change and
re-running: the even scenario panics with `off_object 3341, on_other_objects 2009`) and passes
with it; the remaining few hundred points are mask-boundary bleed, the same order as the
pre-keying code measured (471).

### Verification

- Focused suites (`replay::`, `live_ai_truth::`, `live_ai_wait::`, `mask_wait::`): 67 passed, 0
  failed, 12 ignored — including `uneven_frames_with_a_lost_object_replay_and_track_again_like_live`
  (exact replay still matches live; Track Again fuses the same frames), `held_and_track_only_gates_
  are_placed_by_counting_not_by_interpolating`, `a_dropped_record_holds_the_whole_uncertain_
  stretch`, `hybrid_hd_fuses_only_frames_with_their_own_mask`, `counting_places_every_live_number_
  exactly_and_marks_disagreement_uncertain`.
- `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` — clean.
- Full suite `cargo test --release -j4 --no-fail-fast -p scancraft-io -p scancraft -- --skip
  discovery` (run 3, on the fixed tree): app **1212 passed, 0 failed, 41 ignored** (1211 before +
  the new test), scancraft-io 147 passed, exit 0.

### The review's notes (not counted as findings)

- The report's "skips the payloads by seeking" claim about the POP 4 frame-time read was wrong —
  corrected in the measurement section above. Only the mock path was measured; Cancel is not
  checked during the read (unchanged).
- "Stop and Pause during the wait work" (section 3) still has no new test covering them; the
  taken-over-lock tests cover reset and a new box during the wait.
- How often a real pass has skipped pictures was not measured here either; the fix covers both
  kinds (numbered-but-skipped and dropped-before-numbering) by construction.
