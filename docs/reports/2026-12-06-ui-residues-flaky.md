# Flaky tests, exact reopen of scanned passes, and UI residue verification

Date: 2026-12-06. Branch `agent/ui-residues` (from `origin/dev` `51643ea`).
Related: [`docs/reports/2026-12-03-ui-round-4.md`](2026-12-03-ui-round-4.md), [`docs/open-issues.md`](../open-issues.md) §3.5.

---

## 1. Flaky lock / recovery tests under load (`dead_pid()`)

**Cause.** `app.rs` (`crash()`), `crates/scancraft-io/src/lock.rs`, and `crates/scancraft-io/src/workdir.rs` tests spawned a short-lived `cmd /C exit 0` child, waited for it to exit (`dead_pid()`), and stripped `process_started_ms`. Under concurrent workspace test load Windows can recycle that exited PID immediately, causing `process_alive(pid)` to succeed for an unrelated process and `same_start(None, _)` to treat it as the original owner. In addition, `liveness_from` mapped a PID whose `process_started_ms` was recorded but could no longer be read back to `Alive` instead of `Unknown`.

**Fix (commit `2779c1f`).**
- Replaced `dead_pid()` with `const NEVER_A_PID: u32 = 0xFFFF_FFFC` (invalid PID on Windows, above `i32::MAX` on Unix) and preserved `process_started_ms = Some(1)` in the crash / stale-owner test fixtures (`apps/scancraft/src/app.rs`, `crates/scancraft-io/src/lock.rs`, `crates/scancraft-io/src/workdir.rs`).
- Hardened `liveness_from` in `crates/scancraft-io/src/lock.rs` so a recorded `process_started_ms` whose live start time cannot be read maps to `Liveness::Unknown` rather than `Alive`, covered by `lock::tests::never_a_pid_is_not_alive_and_unreadable_start_time_is_unknown`.

**Load verification.** `app::tests::bundles_left_open_by_a_crash_are_offered_for_recovery` passed **20/20** under concurrent workspace build/test load, and `cargo test -p scancraft-io` passed **65/65** (0 failed).

---

## 2. Exact reopen of scanned passes

Reopening a project rebuilds captured passes via `Tracker::from_keyframes` → `rebuild()`. Four differences separated the rebuilt surface and continuation tracker from the live capture:

1. **Missing free-space carving:** `Keyframe::from_data` reloaded `view: None`, so surfels carved away during live scanning came back on reopen.
2. **Quantised vs `f32` normals:** live fusion received full `f32` normals while stored keyframes keep `i8`-quantised normals (`PackedPoint`), shifting borderline surfel confidence and support around `SurfaceFilter::min_confidence = 2.5`.
3. **Different registration model:** live tracking voxelised the dense frame (`sample`), whereas `rebuild()` voxelised the thinned `PackedPoint` surface.
4. **Lost adapted support-cell width (`coarse_voxels`):** `Tracker::start_world` calls `SurfaceModel::set_point_spacing(median / fx)` on the live `SurfaceModel`, widening `filter.coarse_voxels` above the default `4` (even at POP 4 typical focal lengths/depths), without updating `TrackerConfig` or persisting it — causing `from_keyframes` to rebuild sparser captures with too small a support neighbourhood.

### Step 2A — Rebuild equals live capture

- `crates/scancraft-slam/src/carve.rs`: quantised `FreeSpaceView` to `(scale_mm: f32, near: Vec<u16>)` (`0.1 mm` default, scaling up for depths > `6553.5 mm`), halving memory (`size_bytes = near.len() * 2`), with `PartialEq`, accessors, and `FreeSpaceView::from_u16`.
- `crates/scancraft-slam/src/surface.rs`, `lib.rs`: added `coarse_voxels: Option<i32>` and `registration: Vec<PackedPoint>` on `Keyframe` (plus `view`, `registration`, `coarse_voxels` on `KeyframeData`); synced `config.noise.surface.coarse_voxels` from `start_world`; packed `thinned` and `sample` through `PackedPoint` prior to both live `fused.submit` / `registration_model_add` and storage; `rebuild()` uses stored `registration` when present; `from_keyframes` restores max `coarse_voxels`. Added `from_keyframes_matches_live_fused_points_and_registration_model_exactly` proving bit-identical `position`, `normal`, `confidence`, and `registration_model` surfels on depth carving plus `< 0.001 mm` ICP continuation match.
- `crates/scancraft-io/src/project.rs`, `bundle.rs` & `apps/scancraft/src/{project.rs,dev.rs}`: persisted optional per-keyframe `pass-<id>/views.bin` (`SCVW` format v1, mapped to `Item::Keyframes` in bundles; `FORMAT_VERSION` unchanged). **Backward compatibility:** projects saved without `views.bin` still open and rebuild via `VoxelMap::from_points` with `view: None`, covered by `project::tests::an_older_project_without_views_bin_still_loads_and_rebuilds`.

### Step 2B — Non-bit-exact object label reuse & Object row key check

- `apps/scancraft/src/isolation.rs`: extended `ObjectMask` to format v4 (`MASK_VERSION = 4`, still reading v3) with optional `kf_key` (`keyframe_identity` over `(id, discarded, pose)` + optional `table`) and surfel `positions`. On a `kf_key` hit whose point count/positions still differ slightly, `mask_for` transfers labels by nearest neighbour within one `fusion_voxel_mm` cell (`transfer_by_nearest`) while preserving `unsure`, `support`, and `fallback` instead of re-segmenting.
- `apps/scancraft/src/ui_panels.rs:2267` (`Object` row) and `apps/scancraft/src/app_clean.rs:292` (`unsure_isolations`): switched from unchecked `isolation::cached` to `isolation::cached_matching`, which checks `MaskSlot`'s registered `expected_kf_key` / `expected_pos_key` updated on load (`app_project.rs`), capture finish (`app.rs::take_tracker_state`), and rebuild (`JobResult::Rebuilt`), preventing stale on-disk masks from showing instead of `"Not worked out yet"`.

### Verification: load counts & `tools/eval` comparison

| Check | Before (on `2779c1f`) | After (`agent/ui-residues`) |
| --- | --- | --- |
| `a_reopened_scanned_pass_shows_the_same_automatic_object_choice` (20x under concurrent `cargo test --workspace`) | 20/20 passed | **20/20 passed** |
| `a_continued_pass_of_a_read_only_project_keeps_both_sessions_when_saved_elsewhere` (20x under concurrent `cargo test --workspace`) | 20/20 at `0.5 mm`; 20/20 at `0.05 mm` (local machine) | **20/20 passed** at strict `< 0.05 mm` reload bound **and** `reloaded_fused == live_fused` |
| `scancraft-slam --lib` / `scancraft-io --lib` | — | **29/29** passed / **66/66** passed |

Evaluation comparison (`tools/eval/run.sh --quick --real` + `tools/eval/compare.py`, synthetic `14 scenes, 33 plane cut passes, 3 alignment scenes, 29 isolation passes` plus real `revo-shell-v1` Make Solid end-to-end with `wall_median_mm = 3.0185`, `genus = 10`):
- **Before:** `eval-before/summary.json` (855 s) — 12/12 plane cut, 3/3 align consistency, 100.0% lowest isolation kept share.
- **After:** `eval-after/summary.json` (611 s) — **No compared number differs (2,562 numbers compared; 14 timing/memory values excluded)**.

---

## 3. UI residues verified on Windows (`--auto`) and fixes

Audited all nine items of `docs/open-issues.md` §3.5 with live Windows `--release --auto` runs on `revo-shell-v1` (`S1`–`S3`), simulator passes, and saved `.scancraftz` bundles (screenshots kept outside the repository in `<artifact-dir>/scratch/ui-shots/`):

| §3.5 Item | Verdict on Windows | Evidence / Action |
| --- | --- | --- |
| 1. Reopened scanned project red / "not sure" | **Fixed + verified** | Unsure mask stays untinted; Step 2 makes reopened surface match live and preserves `object.bin` labels via `kf_key` / `cached_matching`. |
| 2. Amber dot on freshly scanned pass | **Confirmed OK** | `04-selected-pass-rows.png`: Pass 1 shows reference blue dot, Pass 2 shows amber Unaligned dot (`align_dot_tip` explains reason). |
| 3. Camera Inset active with no scanner | **Confirmed OK** | No-scanner `--auto` shows `No scanner` / `Scanner Not connected`; Scan stage test `the_camera_inset_button_is_disabled_until_a_scanner_is_connected` passes. |
| 4. Align All composed pair next to "Good" | **Verified in window** | `01-align-all-composed.png` (3-pass `revo-shell-v1` Align All): row reads `S1 ↔ S2: composed via S1 → S3 → S2 · Good · wall 3.11 mm · RMS 0.59 mm`. |
| 5. History "0.0 MB held" | **Verified in window** | `05-camera-inset-history-tab.png`: shows `2 steps kept · 15 MB held by the history` (sub-tenth wording verified by unit test). |
| 6. Bundle tab name shortened despite free room | **Fixed + verified** | Replaced the fixed `220.0 pt` clamp with adaptive `tab_widths` (`ui_shell.rs`): tabs expand evenly into free strip space up to their natural width, keeping the `220.0 pt` cap only when crowded. Verified by `long_tabs_expand_into_free_strip_room_and_keep_the_cap_when_crowded` and `05-camera-inset-history-tab.png` (`"Shell part outside long bundle name"` shown whole without ellipsis). |
| 7. Plane Cut "Deletes" / note clipping | **Fixed + verified** | `ui_panels.rs:1299` changed from fixed-height `kit::row` to `kit::status_row`. Verified in `02-planecut-1600x1000.png` and `03-planecut-1280x720.png`: `"Deletes"` row and notes wrap with footer buttons pinned cleanly and zero clipping. |
| 8. Selected pass Object / Source rows | **Fixed + verified** | Renamed duplicate `"Captured with"` software version row in `ui_panels.rs:983` to `"Software"` (`Source: Captured with <model>` kept at `:2207`). Verified in `04-selected-pass-rows.png` and stale-key check in `the_selected_pass_names_where_it_came_from_and_what_the_object_is`. |
| 9. Removal marks pass vertex work on real GPU | **Measured on Radeon 890M** | Release `--auto` over 300 frames on `revo-shell-v1/S2/raw_preview.ply` (`683,528` pts, `1600x1000`, AMD Radeon 890M): plain Align view `13.31 ms/f` (`75.1 fps`), `Remove Outliers` (`tool:outliers`, marks tint) `17.68 ms/f` (`56.6 fps`), `Remove Strays` (`tool:strays`, 2nd `has_marks` pass) `19.15 ms/f` (`52.2 fps`). Interactive; `PointSlot::has_marks` avoids extra vertex work on unmarked layers. |
