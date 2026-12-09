# AI engine and model handling: review fixes (2026-12-08)

Branch `agent/j-20261208-110701-cefb`, from `agent/night-1207` (`b62bc5f`). Seven findings of the
independent review of `docs/reports/2026-12-07-ai-review-fixes.md` plus one user decision. Each
finding was checked against the code first; all seven held. No GPU / models here: everything is
tested model-free (stubs, fake backends, temporary selection-cache paths). Scope kept to
`apps/scancraft/src/{ai_pack,live_ai_bench,ui_ai,app}.rs`.

## 0. User decision: the memory gate is off for every slot

`FastSlotKind::skips_low_quality_memory` is `false` for Live and PostScan by default (the validated
behaviour). `SCANCRAFT_SAM2_MEMORY_GATE=1` turns it on **for the live slot only**, `=0` (or unset) leaves
it off; the post-scan slots never skip (their results are what the PyTorch parity check validates).
The pure rule is `FastSlotKind::gate_with(env)`. Test:
`the_memory_gate_is_off_for_every_slot_unless_the_live_slot_is_asked` (replaces the assertion "on for
live" in `live_segmenter_keeps_no_vision_cache_and_post_scan_keeps_one`). The 2026-12-07 report's §2 and §7.1
describe the old default; this report supersedes them.

## 1. Verdicts

| # | finding | verdict | change |
| --- | --- | --- | --- |
| 1 | bench ignores `SCANCRAFT_SAM2_MEMORY_GATE`, keeps a 32-entry vision cache | **fixed** (held: `live_ai_bench.rs` loaded with `PostprocessConfig::default()`; the env var was read only inside `postprocess_config(kind)` in `load_live_engine`) | `postprocess_config` is `pub(crate)`; the live-mask bench loads through `load_live_like` (`postprocess_config(FastSlotKind::Live)` + `set_vision_cache_capacity(FastSlotKind::Live.vision_cache_capacity())` = 0); `baseline_first_load_times` uses the same config; the post-scan bench goes through `SharedAiEngine`, which already uses the `PostScan` config. Every result line carries `gate=on|off` (`[load]`, every scenario line, `[…-excl]`, `[postscan …]`, `[step2] live engine`). |
| 2 | `selection-cache.json` lost update, shared `.tmp` | **fixed** (held: `load_live_engine` read the cache, benchmarked ~20 s, saved its old copy) | `update_selection_cache(path, change)`: one static mutex around reload → change → save (never held across a benchmark or load), returns what it saved. Used by `set_live_variant_override_at`, `rebenchmark_live_at`, the benchmark path of `load_live_engine` (only key / auto choice / benchmarks are written; the on-disk `user_override_variant` stays; the merged cache is what `accepted_override` then reads) and the 1024 px `load_engine`. Temp file name is unique (pid, time, counter) and removed if the rename fails. |
| 3 | downloads / installs allowed during a stream; lock reset before the engine is replaced | **fixed** (held: only `busy` was checked; `drop_live_lock_for_engine_change` ran at job start) | `begin_engine_replacement()` is the first line of `download_ai_pack`, `install_ai_pack_from`, `remove_ai_pack`, `download_live_512_pack`, `download_mem4_live_pack`, `set_live_ai_variant`, `rebenchmark_live_ai`: refuses while `live_stream_running()` (message "Stop the live preview or scan before changing the AI models"). Job-based ones start with `spawn_engine_job`; `poll_jobs` calls `finish_engine_replacement()` when the result arrives (success **or** failure, because the job unloaded the engines first): `SharedAiEngine::invalidate_live()` + live lock reset. `set_live_ai_variant` (no job) finishes right after the saved choice. |
| 4 | `override_check` refused every choice after a DirectML self-test failure | **fixed** (held: a CPU-timed entry has `self_test_passed = false` when the GPU test failed) | The self-test is required only for a DirectML target; a CPU target needs a timing on provider CPU. |
| 5 | no new warm-up after a variant change while one runs | **fixed** (held: `warm_up_live` returned while `warming_live` was set, and a busy slot counts as loaded) | `warm_up_live` leaves `rewarm_requested` when a warm-up runs; the thread (`warm_loop`) goes round again when it was requested or `live_epoch` moved during its load; the stop path re-checks the flag after clearing `warming_live` (no lost request); a failing load does not loop. |
| 6 | tests weaker than their names | **fixed** | `a_loaded_engine_of_an_older_epoch_reads_as_not_loaded` now stores a value (`slot_loaded_or_busy`, the function behind `is_live_loaded`) and checks current / stale / busy; success paths of `set_live_variant_override_at` and `rebenchmark_live_at` tested with a temporary cache path; the app test no longer calls `drop_live_lock_for_engine_change()` directly: it runs an engine job and polls; new table test over all 7 entry points (see below). |
| 7 | Remove does not reset the lock; failed optional mem4 shown as the live warning | **fixed** | Remove goes through `spawn_engine_job` (lock reset at completion). New `AiPackStatus::optional_models_error`, carried over a refresh like `live_models_error`; the mem4 job's message is "Optional mem4 models missing: …" and the AI dialog shows it as a note under Live tracking; `live_models_error` stays for the default models. |

`post_scan_fast_mode_has_its_own_segmenter_slot` is unchanged (still independent of installed models).

## 2. Tests (all in `cargo test --release -p scancraft --bin scancraft`)

New: `ai_pack::tests::{the_memory_gate_is_off_for_every_slot_unless_the_live_slot_is_asked,
a_benchmark_never_overwrites_a_variant_picked_while_it_ran, rebenchmarking_forgets_the_results_but_keeps_the_users_choice,
a_variant_change_saves_the_choice_and_marks_the_engines_out_of_date, concurrent_writers_lose_no_update_and_leave_no_temporary_file,
a_warm_up_goes_round_again_when_the_variant_changed_during_its_load,
asking_for_a_warm_up_while_one_runs_leaves_a_request_instead_of_being_ignored,
a_choice_that_runs_on_the_cpu_needs_no_gpu_self_test}`, an optional-mem4 case in
`the_512_only_download_tries_every_variant_and_says_which_failed`;
`app::tests::{every_ai_download_install_remove_and_model_entry_point_refuses_while_a_stream_runs,
a_finished_engine_replacement_marks_the_live_engines_out_of_date_and_drops_the_lock_even_when_it_failed,
a_failed_optional_mem4_download_is_a_note_and_not_the_live_warning}`; reworked
`a_live_model_change_makes_the_live_lock_need_a_new_click_and_is_refused_while_streaming`.

Mutation check (against the old behaviour): with the stream check removed from
`begin_engine_replacement` and the `invalidate_live` + lock reset removed from
`finish_engine_replacement`, the three app tests above fail (`every_ai_…` at the stream refusal,
`a_finished_…` at the epoch assertion, the reworked lock test at its "no mask from a lock that lived in
the old segmenter" step); restored, they pass. The selection-cache lost-update test shows the old
sequence (`save_selection_cache` of a copy read earlier loses the choice) next to the new one. The
"override on CPU" test fails on the old `override_check` (it rejected `CPU`, self-test false).

## 3. Windows A/B for the memory gate (the user's run)

The bench now builds its segmenter like the live slot, so the two runs differ only in the gate.
PowerShell, in the repository (needs the installed models and the ONNX Runtime pack):

```
$env:SCANCRAFT_SAM2_MEMORY_GATE = "0"
cargo test --release -p scancraft --bin scancraft baseline_simulator_live_mask -- --ignored --nocapture 2>&1 | Tee-Object gate-off.log
$env:SCANCRAFT_SAM2_MEMORY_GATE = "1"
cargo test --release -p scancraft --bin scancraft baseline_simulator_live_mask -- --ignored --nocapture 2>&1 | Tee-Object gate-on.log
Remove-Item Env:SCANCRAFT_SAM2_MEMORY_GATE
```

Every `[…]` result line starts with `gate=off` / `gate=on`, so a log says which side it is. Compare
`leak=` (percent) and `sam=` (ms) per scenario and variant (`512-mem2-fp16`, `1024-fp32`) and the
`[…-excl]` follow IoUs. If `gate=off` leaks no more than `gate=on`, nothing else is needed (the default
is already off); if `gate=on` is clearly better, set the live slot's default in
`FastSlotKind::skips_low_quality_memory` (`gate_with`) and re-run `validate_sam2_video.py`.
`baseline_first_load_times`, `bench_step2_cached_load_times` and `baseline_post_scan_ai_segment` also
print the gate state; the post-scan one always shows `gate=off`.

## 4. Not changed / open

- Not run: the real SAM engine, DirectML, the Windows A/B above (no GPU or models here); the bench itself
  was only compiled (`#[ignore]` tests).
- The live runner still reads the epoch per frame inside `worker.rs` / `live_ai.rs` (out of scope); the lock
  reset is done by the app when the replacement finishes, as before, just at the right moment.
- A stream starting while an engine job runs is refused since the review fixes (§5, finding 2).
- `load_engine` (1024 px) now saves through the locked update as well; its behaviour is otherwise unchanged.

## 5. Review fixes (second review, 3 low findings)

| # | finding | verdict | change |
| --- | --- | --- | --- |
| 1 | the rebenchmark job loads the live engine, then `finish_engine_replacement` bumps the epoch again, so the engine just benchmarked reads stale and reloads on the next stream's first frame | **fixed** (held: `rebenchmark_live` bumps in `rebenchmark_live_at`, loads via `with_live_segmenter_meta`, then `poll_jobs` bumps again; `set_live_ai_variant` warmed up, the job path did not) | `ScanCraftApp::engine_replacement_rewarm` is set by `rebenchmark_live_ai`; `poll_jobs` calls `ai_engine.warm_up_live()` right after `finish_engine_replacement`. Download / install / remove jobs only unload, so they need no warm-up and do not set it. Test `a_finished_benchmark_job_asks_for_a_new_warm_up_because_its_own_load_is_stale` (via a new `SharedAiEngine::warm_up_requests` counter). |
| 2 | `start_preview` / `begin_capture` ignore a running engine job; its end then drops the lock and bumps the epoch under the running stream | **fixed** (held: neither checked `busy` or `engine_replacement_pending`) | `engine_replacement_blocks_stream()` refuses both with "Wait for the AI model job to finish before starting a live preview or scan". Test `a_stream_cannot_start_while_an_ai_model_job_replaces_the_engines`. |
| 3 | the mem4 test never touched the mem4 message | **fixed** (held: it called only `download_result_message`) | The message moved into `mem4_result_message(&status)`; the test asserts the note text (cause named, not the live-warning wording), the verified and the "did not install" cases. |
