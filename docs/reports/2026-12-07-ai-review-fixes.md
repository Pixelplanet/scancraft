# AI download and post-scan AI Segment: review fixes (2026-12-07)

Branch `agent/j-20261207-220044-9711`, from `dev` `cad67bb`. Findings come from the independent
review of `dev` after `docs/reports/2026-12-06-ai-live-mask.md`; each was checked against the code
before changing it (all five were real). No GPU, ONNX Runtime or PyTorch here: everything below is
tested model-free (unit tests with stubs and a fake live backend). What needs the Radeon / Windows
is listed in §7.

## 1. Post-scan fast 512 px mode shared the live segmenter (medium)

Confirmed: `ai_segment.rs` called `with_live_segmenter_meta`, the instance the live mask
follows its object in (`live_ai.rs` `LiveBackend for SharedAiEngine`). `seg.reset()` + `add_prompt`
in AI Segment emptied or replaced the live SAM memory while `LiveAiState.memo.locked` stayed set.

Changes (`apps/scancraft/src/ai_pack.rs`, `ai_segment.rs`, `app.rs`):

- `SharedAiEngine` has three slots now: `inner` (1024 px post-scan), `live` (live mask) and
  `post_fast` (AI Segment's fast mode). `with_post_scan_fast_segmenter_meta` is the new accessor;
  `ai_segment.rs` uses it for both `run_single_keyframe_with(.., fast_512)` and
  `propagate_and_project_3d_with(.., fast_512, ..)`. `with_live_segmenter_meta` stays the live
  mask's. The slot logic is a small generic `Slot<T>` so it is testable without models.
  Cost: a second 512 px segmenter instance is loaded the first time fast AI Segment is used
  (about 360 MB RSS at 512 px; load ~2.5 s with the selection cache).
- A variant change (`set_live_variant_override`) no longer locks the live mutex (a warm-up holds it
  ~20 s): it saves the choice and bumps `live_epoch`; every fast slot compares its loaded epoch on
  its next use and reloads. The same counter serves `rebenchmark_live`. The 1024 px slot has its own
  never-bumped epoch.
- The status readers the UI thread calls (`provider_summary`, `live_summary`,
  `active_live_variant`, `is_live_loaded`, `clear_vision_caches`) use `try_lock`: they reported
  nothing / skipped while a load runs instead of freezing the window (same cause as the finding,
  found while fixing it). A busy live slot counts as "loaded" so no second warm-up starts.
- `unload()` before a download / install / benchmark moved from the UI thread into the job closure
  (it waits for a load or a running frame).
- Live lock: `ScanCraftApp::set_live_ai_variant` and `rebenchmark_live_ai` are **refused while a
  Live Preview or capture runs** ("Stop the live preview or scan before changing the live AI
  model"). Every engine replacement (variant change, rebenchmark, download, install) calls
  `drop_live_lock_for_engine_change` = `LiveAiState::reset()` when the live mask is on, so the next
  frame starts from nothing and the HUD says "Click the object…"; the status line adds "click the
  object again to lock it".

Tests (all in `apps/scancraft`, run in `cargo test --release -p scancraft --bin scancraft`):

| test | what it pins |
| --- | --- |
| `ai_pack::tests::post_scan_fast_mode_has_its_own_segmenter_slot` | distinct slot, and a held live slot does not block AI Segment's accessor |
| `ai_pack::tests::changing_the_live_variant_never_waits_for_a_busy_live_slot` | holds the live slot, calls `set_live_variant_override_at` on a thread with a 10 s timeout (the old code hangs), checks the saved choice and the epoch |
| `ai_pack::tests::status_reads_do_not_wait_for_a_load_in_progress` | a load in progress, all UI-thread reads return at once |
| `ai_pack::tests::a_slot_reloads_only_when_its_epoch_moves_or_it_is_stale` | slot semantics |
| `app::tests::a_live_model_change_makes_the_live_lock_need_a_new_click_and_is_refused_while_streaming` | fake live backend: lock held, refused change keeps it, engine replacement drops it, no propagation without a click, a new click locks again |

Mutation check: with the `live_ai.reset()` call in `drop_live_lock_for_engine_change` removed the
last test fails (assertion at the "no mask from a lock that lived in the old segmenter" step); put
back, it passes. The old `set_live_variant_override` cannot be run against the new test (different
signature); it took the live mutex, which the test holds, so it would time out by construction.

## 2. Memory-encoder skip changed SAM 2.1 behaviour (medium)

Confirmed: `video.rs` skipped `memory_encoder` + `bank.insert` for non-prompted frames with
`object_score_logit <= 0` or `iou < 0.5` (commit `eb015ce`). SAM 2 writes memory for every frame,
and `tools/sam2/validate_sam2_video.py` was run on the old behaviour only.

- New `PostprocessConfig::skip_low_quality_memory`, **default `false`** (every frame written, as
  validated). Decision in the pure function `should_write_memory` (tests: default writes
  absent-object frames, gate skips low score / low IoU, prompted frames always written).
- Where it is on (`ai_pack.rs` `FastSlotKind::skips_low_quality_memory`): **only the live mask's
  segmenter**. Reason: every live number in `2026-12-06-ai-live-mask.md` §3 (0.0 % leak on the
  simulator scenes, 110-121 ms/frame) was measured with the skip in place, and a lost or absent
  object must not poison the memory of a stream that runs for minutes. **That evidence is not an
  isolated A/B**: the skip came in with the pose-warp, erosion and time-lag changes. Off for the
  1024 px Propagate All and for AI Segment's fast mode (post-scan results are what the PyTorch
  check validates).
- `SCANCRAFT_SAM2_MEMORY_GATE=0|1` forces it off / on for both kinds, for A/B runs.

## 3. Hugging Face fallback could not finish an install (medium)

Confirmed: `download_pack` used `?` on the two 512 px downloads, so with GitHub unreachable the
runtime (NuGet) was never fetched.

- `download_pack` is split into `run_pack_download` (network steps behind a `PackFetcher` trait;
  every step is tried whatever happened before) and `finish_pack_download` (verification and
  status). Only a missing 1024 px model or runtime is an error (`Err`, with the 512 px reason
  appended). Missing 512 px models give `Ok(status)` with the new
  `AiPackStatus::live_models_error: Option<String>`.
- App: `download_result_message` turns that into the status line ("AI models ready, but the fast
  512 px live models are missing (…). Live masking uses the slower 1024 px model; install the 512 px
  live models again later from the AI dialog."); the AI dialog shows a warning row under "Live
  tracking" (`ui_ai.rs`, 3 lines). The existing "Download 512 px Live Pack" button is the retry.
- The 512 px-only downloads (`download_live_512_pack`, `download_mem4_live_pack`) now try both
  variants; an error only when none installed, otherwise `live_models_error`.

Tests: `github_down_still_fetches_the_runtime_and_names_the_missing_live_models` (stub fetcher:
GitHub fails for all, Hugging Face works; asserts the runtime was fetched; this fails on the old
early-return structure), `a_missing_1024_model_or_runtime_is_reported_as_blocking_but_the_rest_still_runs`,
`the_512_only_download_tries_every_variant_and_says_which_failed`,
`app::tests::the_download_status_line_names_missing_live_models`.

## 4. 32-entry vision cache never hit by the live segmenter (low)

Confirmed (`video.rs`: key includes the frame index and a content fingerprint; live frames are new
every time). The cache is now its own type `VisionCache` with a settable capacity
(`Sam2VideoSegmenter::set_vision_cache_capacity`, `vision_cache_len`,
`DEFAULT_VISION_CACHE_CAP = 32`). `FastSlotKind::Live` loads with capacity **0** (nothing stored, so
nothing to clear at the start or end of a stream: that part of the brief needs no change in
`worker.rs` / `live_ai.rs`); AI Segment's fast mode and the 1024 px engine keep 32 (their warm
clicks, 35 ms / 93 ms in the old report, rely on it). Tests: `vision_cache_is_bounded_fifo`
(replaces the old test that re-implemented the logic), `vision_cache_of_capacity_zero_stores_nothing_and_shrinking_drops_entries`,
`live_segmenter_keeps_no_vision_cache_and_post_scan_keeps_one`.

## 5. User-chosen variant loaded without a self-test (low)

Confirmed: `load_live_engine` loaded the override with an explicit provider
(`ExecutionPreference::DirectMl`), which skips the DirectML-vs-CPU self-test, in both the cached
and the benchmark path. Now `override_check` accepts the override only if its benchmark entry
exists, `self_test_passed`, has a timing, and ran on the provider it will be loaded with (the
entry's provider string equals `CachedProvider::display()`); otherwise the benchmark's winner is
used and the live summary says "… · chosen model not used: <why>" (also logged). Test:
`a_chosen_variant_without_a_passed_self_test_is_not_used` (passed, failed self-test, other
provider, no benchmark, not installed). The existing selection-cache test now uses real provider
strings.

## 6. Not changed / for the other chain

- `live_ai.rs` / `worker.rs` untouched. The lock reset goes through the existing public
  `LiveAiState::reset()` from `app.rs`. A cleaner design would let the live session report "my
  engine was replaced" (e.g. return the epoch in `LiveBackendMeta`) so the runner resets by itself;
  that needs `live_ai.rs`.
- The live runner still calls `with_live_segmenter_meta` per frame; the 1024 px fallback (no 512 px
  models) is unchanged.
- `scancraft-driver-revopoint` shows one dead-code warning for `connect_lock` on Linux: not from
  this change.

## 7. Please re-run on Windows (GPU, real models)

1. `tools/sam2/validate_sam2_video.py` (PyTorch parity) is valid again for the default config
   (gate off). Re-run the live simulator table (`apps/scancraft/src/live_ai_bench.rs`
   `baseline_simulator_live_mask`) once with `SCANCRAFT_SAM2_MEMORY_GATE=1` and once with `0` on
   `512-mem2-fp16` and `1024-fp32`: if `0` leaks no more, switch the live default off and delete the
   flag's `Live` special case in `FastSlotKind::skips_low_quality_memory`.
2. AI Segment fast 512 px click while the live mask is locked and a stream runs: the live mask
   must keep following; the first fast click loads a second engine (~2.5 s cached).
3. Live model dropdown / Re-run Benchmark: refused while Live Preview runs, works when stopped, and
   the live mask asks for a new click afterwards; the window must not freeze during a warm-up.
4. Download with GitHub blocked (e.g. a bad `SCANCRAFT_SAM2_RELEASE_BASE`): 1024 px from Hugging
   Face, runtime installed, the status line names the missing 512 px models.
5. `bench_step2_cached_load_times` (the second fast engine adds a load, the first click of AI
   Segment fast mode now includes it).

## 8. Rerun the tests

```
. ~/.cargo/env; export CARGO_TARGET_DIR=$HOME/target
cargo test --release -j$(nproc) -p scancraft-segment --lib
cargo test --release -j$(nproc) -p scancraft --bin scancraft -- ai_pack:: a_live_model_change the_download_status_line
cargo test --release -j$(nproc) --workspace
```

## 9. Review fixes (second review, run 3)

The second review found three problems in the first round's fixes. Each was checked against the
code first; all three held.

1. **Medium, fixed: a variant change left a stale engine reading as loaded.** `set_live_variant_override`
   only bumps `live_epoch`; the old engine stayed in the slot, so `is_live_loaded()` was true (no
   warm-up), `live_summary()` / `active_live_variant()` kept naming the old model, and the new one
   loaded on the first live frame of the next stream. Now `Slot::peek_current(epoch, ..)` counts a
   value loaded for an older epoch as not loaded; the three readers use it; and
   `ScanCraftApp::set_live_ai_variant` calls `warm_up_live()` after the bump, so the chosen variant
   loads in the background. Test: `a_loaded_engine_of_an_older_epoch_reads_as_not_loaded`.
2. **Low, fixed: a busy slot never cleared its vision cache.** The comment promised a clear "at the
   next run" that nothing did. `Slot::clear_or_defer` clears at once when the slot is free, else sets
   a flag; `with_segmenter` and `with_fast_segmenter_meta` take it (`take_clear_request`) at the
   start of their next run. Test: `a_cache_clear_that_finds_the_slot_busy_is_done_by_its_next_run`.
3. **Low, fixed: `live_models_error` lost on the next refresh.** `ScanCraftApp::refresh_ai_status`
   now passes the fresh disk status through `ai_pack::carry_live_models_error`, which keeps the last
   download's reason while the folder, the installed fast variants and the mem4 state are unchanged
   (an install changes them, so the reason clears itself). Test:
   `a_refresh_keeps_the_download_error_until_something_is_installed`.

Not changed: the review's narrow-window note (downloads allowed while a stream runs).
