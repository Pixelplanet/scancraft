# Still-background notice review fixes (2026-12-31)

Branch `agent/j-20261231-044839-62b1`, continuing from WIP commit `1234b777` on `agent/j-20261231-015932-0adb`.

## Checklist

### Findings (high -> medium -> low, deduplicated across all three reviews)

- [ ] **1. [HIGH] Depth coverage on POP 4 camera sizes (`notice-core` #1)** — Give the simulator / notice tests the POP 4's real depth (640x512, fx 742) and colour (1280x1024, fx 1565) sizes, fit `DepthView::new`'s colour patch footprint to the projection, and verify all good scenes (zero alarms, zero lost frames) and bad scenes (including far-vase fast turn and faint Hybrid HD part).
- [ ] **2. [HIGH] Full-field HD `Alarm` leaves wrong-pose colour pictures when nothing is kept and Stop runs before Release (Review 3 #2; pairs with `notice-app` #3)** — Drop/void colour pictures immediately on `Alarm` when `!kept` (not only on `Release`), and clear stale `pass.rgb_keyframes` when Continue Pass starts on a tracker with `!t.has_model()`.
- [ ] **3. [HIGH / MEDIUM] Hybrid HD `observe_hybrid` leaves proven keyframes in `pending_keyframes`, and a stopped turntable with motion behind it takes back the whole pass (`notice-core` #2, Review 3 #3)** — Clear `pending_keyframes` and `run` on `Said::Agrees { proven: true }`; on `Stands`, if poses already turned >= 20 deg over pending keyframes, take back only keyframes stored since the first interval of the run and do not call `start_over`.
- [ ] **4. [HIGH / LOW] `LeftByWorker::give` merges colour pictures at Stop by count only (`notice-app` #6, Review 3 #1)** — Carry `voided` / session boundary cleanly, truncate to `before` (or `0` only when appropriate) and replace this session's pictures from `LeftByWorker::pictures` with fresh sequential ids (only when the worker had a colour recorder).
- [ ] **5. [MEDIUM] Hybrid HD deletes the good colour map after a notice that keeps frames (`notice-core` #3)** — Add `ColorTracker::forget_from(frame)` (with frame id on colour keyframes/landmarks) and call it with the first taken-back frame instead of `p.restart()`, preserving `led` and `first_step` (and handling empty-map fallback safely).
- [ ] **6. [MEDIUM] `TurntableFilter::restart_region_search` leaves stale `registration_limit_mm` after `start_over()` (Review 3 #8)** — Remember whether `hybrid_background` armed `split_distant_layer`, clear `registration_limit_mm` and restore `split_distant_layer` in `restart_region_search()`.
- [ ] **7. [MEDIUM] Stop while an unproven Hybrid start is still running leaves stale "40 000 points so far · finishing the surface..." status and keeps hidden items hidden (`notice-app` #1)** — In `refresh_finished_pass`, treat every `taken && after == Some(0)` pass the same regardless of `before`.
- [ ] **8. [MEDIUM] `pass.layer.retain(|_| false)` on `rgb_keyframes_voided` does not bump `pass.layer.generation` (`notice-app` #2, Review 3 #6)** — Bump `self.next_generation` and `pass.layer.generation` when `retain` removes points.
- [ ] **9. [MEDIUM] Continue Pass drops and voids colour pictures across all sessions instead of only the current session (Review 3 #7)** — Scope `rgb_keyframes_dropped` and `rgb_keyframes_voided` to `pictures[pictures_before..]` in both `app.rs` and `replay.rs`.
- [ ] **10. [MEDIUM] Toast invites user to restore frames when nothing was kept (`notice-app` #4)** — Offer the restore sentence in `poll_updates` only when the pass still has a non-discarded keyframe; otherwise say nothing was left so it starts again.
- [ ] **11. [LOW] Frames taken out before a start-over can be restored into the new world frame (`notice-core` #5)** — Record the tracker's next keyframe id on `start_over` as the start of the present world frame, keep it with the pass, and refuse to restore older frames in `set_frame_discarded` with a clear explanation.
- [ ] **12. [LOW] Full-field HD hold never ends for a small or slowly turning part (`notice-core` #4)** — In `observe_held`, keep the old reference (up to ~3 s) and leave `run.released` untouched when no match moved >= 4 px.
- [ ] **13. [LOW] Pause (`PAUSE_LOOK` & paused-frame flush) and `track_only` branches miss still-background drains (`notice-app` #5, Review 3 #9 pts 2-3)** — Drain `take_still_background_rgb_voided` (and discard/picture queues in `track_only`) after `flush_late_fusion` and `track_only`, clearing carried points/pictures/drops and sending the update even without points (without touching `window_hint`).
- [ ] **14. [LOW] Undo of a frame edit made in a pause silently brings back frames the notice took out later (`notice-app` #7)** — Record notice-discarded frame ids during a capture and mark them `discarded = true` in unfinished history snapshots in `finish_capture_states`.
- [ ] **15. [LOW] Replay / Track Again differs from live pass when paused during an unproven new start (`notice-app` #8)** — Drop an unproven trial (or flush deferred safely without breaking marker-timed Full-field pauses) before `tracker.note_pause()` in `replay.rs`.

### Final checks & reporting

- [ ] **16. Workspace check clean:** `cargo check --release --workspace --exclude scancraft-splat --tests --examples`
- [ ] **17. Core crate tests pass:** `cargo test --release -j4 -p scancraft-pipeline -p scancraft-color -p scancraft-slam -- --skip discovery` (known red `handheld_printed_table_corrects_is_deterministic_preserves_surface_and_cancels_fast` left untouched)
- [ ] **18. Touched app tests pass:** run touched app test modules with `--test-threads 1`
- [ ] **19. Notice test suite on real POP 4 sizes:** run good and bad scenes (including ignored honest/bad matrices) and record before/after numbers
- [ ] **20. Documentation updated:** add "After the joined review" to `docs/reports/2026-12-31-background-notice-hybrid.md`, update `AGENTS.md` session log, finalize this report and `/home/agent/job/result.md`
