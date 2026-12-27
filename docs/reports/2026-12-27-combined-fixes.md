# Fixes for the combined-review findings, 2026-12-27

## Result

Three findings from the independent review of `origin/agent/hand-turned...origin/agent/combined-1227`
(ada6d73a). Each was checked in the code before anything was touched. All three hold; all three
are fixed, each with a test seen failing without the fix and passing with it. Finding 1 is not
caused by the merge — it sits on hand-turned alone, in a place neither piece's review covers.
Findings 2 and 3 are in the combined Track Again paths. Simulator only: no scanner, no real
recordings, nothing clicked through in a window.

## Finding 1 (HIGH): Continue Pass of a hand-turned Color pass locks a round part at any angle

**Holds.** Confirmed in the code and with a simulated tracker test.
`crates/scancraft-slam/src/lib.rs` returned to `locate_frame` before the object-only "never on a
round or flat view" guard, so while locating (Continue Pass) the guard never ran; and
`locate_frame`'s Continue-Pass refusals (flat, look-alike, turned frame, residual) sit behind
`geometry_motion()`, which is false with Color. A round view was placed by shape alone against the
stored views and fused there; the new session's colour estimator has no keyframes yet, so the
print had no say.

**Fix** (ed57772e): the guard now runs before the locating return. While locating, the refusal is
`lost_while_locating` (the pass stays locating) instead of `reject_registration`; a shape-tracked
pass refuses a smooth round part there as "alike", this one as "ambiguous".

**Test:** `return_tests::a_continued_colour_pass_does_not_lock_a_round_view_by_shape_alone` — a
smooth cylinder, 60 colour-built frames in the first session, `begin_locating`, then 6 frames at
40–300° with colour context but no pose hint. Without the fix it fails with "turned 40 deg:
placed 40 deg off" (the reviewer measured 6/6 wrong locks, 32–152° off); with it every frame is
refused and the pass stays lost.

## Finding 2 (MEDIUM): Track Again runs a continued session with no mask at all, unmasked

**Holds.** Confirmed in the code and with an app test. `apps/scancraft/src/replay.rs` built the
live-to-device frame map only from tracking rows and Mask events. A continued session in which no
frame ever got a mask has neither, so it was called "unmappable": all its frames were tracked and
could be fused unmasked (table, hands), and the card wrongly said the masks cannot be matched to
the recording, offering only Keep Both.

**Fix** (58483c6b): a session is called unmappable only when one of its gates decided anything but
Hold — only then is there a mask or a track-only step whose frame the map must place. An all-Hold
session keeps its empty mask record, which defaults every frame to Hold, so its frames are skipped
as held instead of tracked unmasked. (`device_of` returns None exactly when the map is empty, so
the post-loop check covers the case the Gate arm used to catch; the genuinely unmappable fallback
is still pinned by the updated second half of
`track_again_finds_masks_by_device_time_when_live_and_replay_frame_numbers_differ`, which now uses
a Masked gate with no Mask event.)

**Test:** `track_again_skips_a_session_whose_every_gate_was_held_as_held` — 40 Hold gates, no
tracking rows. Without the fix it fails with "40 frames were tracked unmasked"; with it no rows
are produced, every decoded frame is skipped as "held by the object mask", and no "cannot be
brought together" message appears.

## Finding 3 (LOW): Track Again does not move the platter region with the pass

**Holds.** Confirmed by code read and with an app test. `apps/scancraft/src/track_again.rs` moved
the new result's keyframes, pictures and markers by the frame link, but `turntable_region` stayed
in the run's own frame; after a Replace, Continue Pass reads it there
(`PassMeta::turntable_region`). Small for a standing scanner (a turn about the platter axis
leaves the region unchanged); it matters when the scanner moved between the two first frames.

**Fix** (2dce596e): the region moves by the link in the same block as everything else
(`scancraft_pipeline::turntable::region_in_frame`).

**Test:** `track_again_moves_the_turntable_region_by_the_frame_link` — a turntable pass; the plain
run links identity and keeps the run's own region, a run whose live scan lay elsewhere gets
link ≈ s and must give region == region_in_frame(plain region, link). Without the fix it fails
with "the region did not move by the link" (offset -209.0 vs -168.2); with it the region matches
within 0.5 mm / 0.5°.

## Not counted by the reviewer, left alone

A hand-turned pass whose frames were all held refuses Continue with the mask on as "This pass
holds the whole view" (`app.rs:2314-2321`), which is untrue. Out of scope for this job; noted here
so it is not lost.

## Verification

- Each new test seen failing without its fix (outputs quoted above) and passing with it; all
  three pass in the final tree.
- `cargo test --release -p scancraft-slam -j 4 -- --skip discovery`: 216 passed, 0 failed,
  9 ignored.
- `cargo test --release -p scancraft-pipeline -j 4 -- --skip discovery`: 206 passed, 0 failed,
  24 ignored.
- `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`: exit 0 (the sandbox lacked
  `x86_64-w64-mingw32-gcc`, which zstd-sys needs for its C build; installed
  `gcc-mingw-w64-x86-64`, no repo change).
- Full app suite `cargo test --release -p scancraft -j 4 -- --skip discovery` on the fixed tree,
  two runs: 1077 passed / 2 failed and 1076 passed / 3 failed (41 ignored both). **The failures
  are pre-existing load flakes, not brought in by these fixes:**
  - A full-suite run on the **base** ada6d73a without the fixes fails the same way: 1074 passed /
    3 failed (`check_pass_fix_tests::continued_pass_pictures_move_with_their_own_sessions_frames`,
    `check_pass_fix_tests::pictures_without_a_log_move_with_their_frames_by_pose`,
    `app::tests::audit::results_do_not_outlive_a_change_of_their_passes_frames`).
  - The same four-test group run on both trees gives the same results: fixed tree 2 passed /
    2 failed, base run 1 2 passed / 2 failed (identical tests and asserts), base run 2 3 passed /
    1 failed. `continued_pass_pictures_move_with_their_own_sessions_frames` failed in every
    loaded run on both trees (6 of 7 runs overall); a two-test group passed on the fixed tree.
  - The failure sets differ from run to run on both trees (different tests, different asserts) —
    load-dependent flakiness of the simulated capture feeding the Check Pass scenarios, on this
    4-CPU sandbox.
  - Code read: the fixes are inert on those paths — the Check Pass tests select no AI mask
    object, so the moved guard short-circuits (`colour_object()` needs the tracker's
    `object_only`, set only when an AI mask object is selected), and the Track Again changes are
    not on the live-capture or Check Pass paths at all.
  - Left alone as instructed (others work there): crates/scancraft-refine, the Check Pass card,
    crates/scancraft-slam/src/recovery.rs — including these flaky tests.

COMBINED FIXES DONE: 3/3, 2dce596e
