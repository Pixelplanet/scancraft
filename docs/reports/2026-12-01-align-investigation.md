# Why Align All sometimes fails to place S1 (`agent/align-investigation`)

Branch `agent/align-investigation` (from `origin/dev` at `e4224aa`), 2026-12-01. **Report only** (no repository code edits; all probes ran in a temporary crate outside the repository and in headless `scancraft.exe --auto`).

## 1. Summary

1. **Exact reproduction found:** Several routine Clean actions (including app defaults) cause `Align All` on `(S2, S3, S1)` (`S2` reference) to place `S3` (`Good`) and reject `S3 ↔ S1` as **`"rejected, the two directions disagree"`** (`EdgeState::Rejected(Rejection::Inconsistent)`), leaving `S1` unplaced (`"could not be placed"`), while selecting `S1` and running `Align Pass` right afterwards succeeds.
   - **Case `3c` (Plane Cut + Isolate on `S1` at grid `min_z + 0.5 mm`, removing `880` pts; raw `S2` & `S3`)**: reproduced both in the library (`S3->S1` `Rejected(Inconsistent)`: `verdict=Good`, `agr=4.02° / 14.20 mm`) and in headless `scancraft.exe --auto` (`"Placed 1 pass in 58 s · could not place S1"` → `Align Pass` on `S1`: `Overlap 31 %`, `RMS 0.29 mm`, `Wall 3.16 mm`).
   - **Case `4b` (`Remove Outliers` at app defaults `12, 3.0` on all 3 passes, removing `8 972` pts total)**: reproduced in the library (`S3->S1` `Rejected(Inconsistent)`: `verdict=Good`, `agr=1.38° / 6.46 mm`) and in headless `scancraft.exe --auto` (`"Placed 1 pass in 46 s · could not place S1"`). Lowering neighbours to `5` (`Case 4a`, matching the `sor_neighbors: 5` saved in `Untitled project.scancraft`) makes `Align All` pass (`agr=1.95° / 3.34 mm`).
   - **Case `5a` (`Remove Strays` on all 3 passes)**: `S3->S1` `Rejected(Inconsistent)` (`verdict=Good`, `agr=1.80° / 10.01 mm`), `Align Pass` succeeds (`0.10° / 0.68 mm` vs truth).
   - **Case `6a` (`Downsample 0.8 mm` on all 3 passes)**: non-deterministically passes or fails on identical inputs across process restarts (`4.09 mm` consistent vs `5.33 mm` / `6.34 mm` inconsistent) because `VoxelFilter::filter` iterates an unsorted `HashMap`.
2. **Core mechanism:** Because `S2` is the reference and `S2 ↔ S1` has almost no shared surface (`Poor`), `S1` can only connect through `S3 -> S1` (only the rim: `~24–30 %` same-side overlap, `~55 %` opposite-face shell). In `align_robust`, `S3 -> S1` (`S3` aligned onto `S1`) finds the exact pose (`0.04–0.14° / 0.28–0.92 mm` from truth, `wall=true`, `score=0.16–0.27`) on every grid in all failing cases, while the opposite **unseeded** feature-RANSAC search `S1 -> S3` (`S1` smooth outside onto `S3` ribbed inside) is fragile and lands in a nearby rim minimum `5.3–14.2 mm` away (`> max_offset_mm = 5.0` or `> max_rotation_deg = 3.0`). `graph.rs` hard-rejects `!r.consistent`, whereas `Align Pass` accepts it and reports `Verdict::Fair` ("Uncertain") / `Both ways: No`.
3. **Note on `origin/dev` (`3a` / `3b` / `3d`):** Without the `agent/table-isolate` fix (`S2` truncated to `145 927` pts by `Plane Cut`), `S2->S3` itself fails consistency (`agr=2.73° / 8.68 mm`), leaving both `S3` and `S1` unconnected. In `0.3.0 (02cf03c)`, `Plane Cut` did not find `S2`'s tilted table (`Case 3e`), so `S2` kept `184 632` pts and `S2->S3` passed.

---

## 2. Reproduction steps

### A. Headless app (`scancraft.exe --new-instance --auto`)

Both scripts below reproduce the failure on `origin/dev` (`e4224aa`, built in `--release` to `E:\Claude\build-align-investigation\release\scancraft.exe`):

1. **Case `3c` (Plane Cut on `S1` alone at `S1`'s grid `min_z + 0.5 mm`)**:
   ```text
   scancraft.exe --new-instance --auto "size:1280,820,import:E:\Claude\testdata\revo-shell-v1\S2\raw_preview.ply,import:E:\Claude\testdata\revo-shell-v1\S3\raw_preview.ply,import:E:\Claude\testdata\revo-shell-v1\S1\raw_preview.ply,onlypass:3,planemargin:0.5,planeisolate:on,removeplane,stage:align,alignall,accept,select:3,align,quit"
   ```
   Observed output:
   - Plane Cut on `S1`: `S1: 880 points below the plane removed (292,742 → 291,862) · Isolate Object kept 291,861 points`
   - `Align All` status & panel: `Placed 1 pass in 58 s · could not place S1 · check the report, then Accept`, `S2: reference`, `S3: Good · wall 3.15 mm · RMS 0.18 mm · from S2`, `S1: could not be placed` (`S1 could not be placed: after Accept, use Align Pass or Point Pairs for it.`), pair `S3 ↔ S1: rejected, the two directions disagree`. Note: `S2` and `S3` were hidden during `onlypass:3`, confirming `Align All` still aligns hidden passes.
   - `Accept` then `Align Pass` on `S1`: `Found a placement for S1 in 24.4 s · check it, then Accept` (`Method: Automatic`, `Verdict: Uncertain`, `Overlap 31 % of the pass`, `RMS error 0.29 mm`, `Wall 3.16 mm (spread 0.37)`, `Piercing 0.0 %`, `Both ways: No · 169°, 158 mm apart`, `Runs: 1 of 6 agree`).

2. **Case `4b` (`Remove Outliers` with app defaults `12, 3.0`)**:
   ```text
   scancraft.exe --new-instance --auto "size:1280,820,import:E:\Claude\testdata\revo-shell-v1\S2\raw_preview.ply,import:E:\Claude\testdata\revo-shell-v1\S3\raw_preview.ply,import:E:\Claude\testdata\revo-shell-v1\S1\raw_preview.ply,stage:clean,sor:12,3.0,outliers,stage:align,alignall,accept,select:3,align,quit"
   ```
   Observed output:
   - Outliers: `S2, S3, S1: 8,972 outlier points removed (1,618,908 → 1,609,936)`
   - `Align All`: `Placed 1 pass in 46 s · could not place S1 · check the report, then Accept`, `S2: reference`, `S3: Good · wall 3.15 mm · RMS 0.18 mm · from S2`, `S1: could not be placed`.
   - `Accept` then `Align Pass` on `S1`: `Found a placement for S1 in 29.8 s · check it, then Accept` (in this run against the refined `S2+S3`, the best candidate landed at `18 %` overlap / `0.96 mm` RMS, `Both ways: No · 170°, 137 mm apart`).

*(Note: Running `removeplane` with all 3 unaligned passes shown leaves `S1` uncut — `"Nothing is below the plane in S1: move it up"` — because `plane_cut.rs:728` sets `grid_z` from `self.data_bbox().min.z` across all shown passes rather than the scoped pass `S1` alone.)*

---

## 3. Root cause in code

1. **Strict unseeded bidirectional consistency gate in `align_all`**:
   - [`crates/scancraft-align/src/graph.rs:115`](../../crates/scancraft-align/src/graph.rs#L115):
     ```rust
     } else if config.require_consistent && config.robust.both_directions && !r.consistent {
         EdgeState::Rejected(Rejection::Inconsistent)
     ```
     (`rejection_label` at [`apps/scancraft/src/alignment.rs:585`](../../apps/scancraft/src/alignment.rs#L585) maps this to `"the two directions disagree"`).
   - `GraphConfig::default()` (`graph.rs:42`) sets `require_consistent: true`, and `RobustConfig::default()` ([`crates/scancraft-align/src/global.rs:145`](../../crates/scancraft-align/src/global.rs#L145)) sets `max_rotation_deg: 3.0` and `max_offset_mm: 5.0`.
   - [`crates/scancraft-align/src/global.rs:420-424`](../../crates/scancraft-align/src/global.rs#L420) computes `consistent` by comparing `best` (`candidates[0]` after settlement) only against the closest feature run in the opposite direction (`c.reversed != best.reversed`) from **raw unseeded `align_global` runs** across 3 voxel scales (`voxel_factors = [0.65, 1.0, 1.5]`).
   - Unlike the symmetry path ([`global.rs:396-403`](../../crates/scancraft-align/src/global.rs#L396)), which seeds reverse ICP from each forward pose to build its twin, `candidates[0]` never runs a reverse-ICP check from `best.transform.inverse()`.

2. **FPFH + coarse-ICP asymmetry on `S3 ↔ S1`**:
   - In `3c`, `4b`, `5a`, and `6a`, running `align_robust(&S3, &S1)` produces `cand0` (`rev=false`, `S3->S1`) at **`0.04–0.14° / 0.28–0.92 mm`** from truth with `wall=true`, `verdict=Good`, `fine.conflict = 0.019–0.048` (`3/3` forward grids accurate in `3c` and `6a`, `2/3` in `4b` and `5a`).
   - Meanwhile, the reverse `align_global(S1, S3)` (`S1` has only a smooth outside dome + rim; `S3` has inside ribs/bosses) has only 3 coarse RANSAC seeds/grids (`8` coarse ICP iters before selecting 1 hypothesis per grid at `global.rs:89-104`). Removing ~`880–3 500` edge/grid/stray points shifts `S1`'s `auto_voxel` (`4.35 → 4.34 mm`) and FPFH neighbourhoods just enough that all 3 `S1->S3` coarse runs settle in a shallow rim minimum `5.33–14.20 mm` off truth (`> 5.0 mm`), flipping `consistent` to `false`.

3. **Why `Align Pass` works when `Align All` fails**:
   - [`apps/scancraft/src/app_project.rs:807-815`](../../apps/scancraft/src/app_project.rs#L807) calls `align_robust(source, union(placed))` and accepts any non-error result even when `!r.consistent` (`alignment::checked_verdict` at [`alignment.rs:27`](../../apps/scancraft/src/alignment.rs#L27) merely caps `Verdict::Good` to `Verdict::Fair` ("Uncertain")).
   - When `S2` and `S3` are already placed together, matching `S1` against `S2 + S3` also supplies more surface along the rim (making `3c` even pass consistency in `Align Pass`: `2.61° / 4.29 mm` in the library).

4. **Why "restarting the app worked"**:
   - **Non-determinism with `Downsample` (`VoxelFilter::filter`)**: [`crates/scancraft-fusion/src/voxel.rs:21,52`](../../crates/scancraft-fusion/src/voxel.rs#L21) collects occupied voxels in `std::collections::HashMap` (`RandomState` seeded per process) and emits points in `HashMap` iteration order. `VoxelMap::from_points` / `Index::new` / FPFH order depends on point order, so identical runs of `6a` (`Downsample 0.8 mm`) in back-to-back processes produced `cons=true` (`0.76° / 4.09 mm`, `Align All` passes) and `cons=false` (`2.91° / 5.33 mm`, `Align All` rejects `S1`).
   - **App state / Clean workflow changes between attempts (`Untitled project.scancraft`)**: Inspection of the saved bundle `E:\Claude\testdata\Untitled project.scancraft` shows the successful session ran with `sor_neighbors = 5` (`pass-4` = `S3` `334 660` pts `object_set=true`, `pass-7` = `S2` `184 439` pts `object_set=true`, `pass-6` = `S1` re-imported and left uncleaned `292 742` pts `object_set=false`), which corresponds to Cases `6c`/`6d`/`6e` where `S3->S1` is consistent (`0.40–1.42° / 1.23–3.95 mm`).

5. **Audit of app-side statefulness & isolation**:
   - **Hidden passes:** `align_all` (`app_project.rs:849-854`) aligns all passes with `p.layer.len() >= ALIGN_ALL_MIN_POINTS (200)` regardless of `p.layer.visible`, whereas Clean tools act on `clean_targets()` (`app.rs:1965`, shown only).
   - **Stale isolation mask:** No stale mask bug after Clean edits (`apply_cleaned` at `app.rs:2663` resets `p.mask = isolation::cache_for(p.meta.table_cut, p.meta.object_set)`, and `mask_key` hashes positions + cut).
   - **Table `support` loss on `Isolate Object`:** `Isolate Object` (`app.rs:3138`) sets `object_set = true` with `table_cut = None`, so `isolation::mask_for` (`isolation.rs:324-326`) sets `support = None` even when `Isolate Object` removed a table (`2a`–`2c`). That weakens the table veto on `S2->S1` (turning `Rejected(Poor)` with `sup=0.002` into `Rejected(Inconsistent)` `verdict=Fair` `amb=98%`), though `S3->S1` still wins in `2a`–`2c`.

---

## 4. Variants tested (library probe on `origin/dev`, `e4224aa`)

Truth comparison uses `S3_TO_S1` and `S2_TO_S1` from [`crates/scancraft-align/tests/real_data.rs:75-78`](../../crates/scancraft-align/tests/real_data.rs#L75). `Align Pass` runs `align_robust(S1, union(S2, S3))` with `support = None` when `S2` & `S3` are placed and an `S1` edge was rejected/unconnected.

| Variant | Pass pts (`S2`, `S3`, `S1`) | `Align All` placed | `S2↔S3` | `S3↔S1` | Truth diff (`S3→S1`) | `Align Pass` on `S1` |
| --- | --- | --- | --- | --- | --- | --- |
| `1a` Raw auto-iso (`S2,S3,S1`, ref `S2`) | `184632, 335321, 292742` | `S2, S3, S1` | `Tree Good` `0.34°/0.54mm` | `Tree Good` `0.52°/1.39mm` | `0.25° / 1.53mm` | `Fair` `23.09°/80.82mm` |
| `1b` Raw auto-iso (`S1,S2,S3`, ref `S1`) | `292742, 184632, 335321` | `S1, S3, S2` | `Tree Good` `0.34°/0.54mm` | `Tree Good` `0.52°/1.34mm` | `0.25° / 1.53mm` | `Good` `0.27°/0.71mm` |
| `1c` Raw auto-iso (`S3,S1,S2`, ref `S3`) | `335321, 292742, 184632` | `S3, S1, S2` | `Tree Good` `0.34°/0.55mm` | `Tree Good` `0.52°/1.39mm` | `0.25° / 1.53mm` | `Good` `0.10°/0.42mm` |
| `2a` Isolate tool on `S2+S3` | `184632*, 335321*, 292742` | `S2, S3, S1` | `Tree Good` | `Tree Good` `0.52°/1.39mm` | `0.25° / 1.53mm` | `Fair` `23.09°/80.82mm` |
| `2b` Isolate tool on all 3 | `184632*, 335321*, 292742` | `S2, S3, S1` | `Tree Good` | `Tree Good` `0.52°/1.39mm` | `0.25° / 1.53mm` | `Fair` `23.09°/80.82mm` |
| `2c` Isolate tool on `S1` only | `184632, 335321, 292742` | `S2, S3, S1` | `Tree Good` | `Tree Good` `0.52°/1.39mm` | `0.25° / 1.53mm` | `Good` `0.10°/0.42mm` |
| `3a` PlaneCut+Iso all 3 (`origin/dev`) | `145927, 333953, 291861` | **`S2` only** | `Rej(Incons)` `2.73°/8.68mm` | `Unreached` (`Good` `0.92°/2.21mm`) | — | — |
| `3b` PlaneCut+Iso `S2+S3`, `S1` raw | `145927, 333953, 292742` | **`S2` only** | `Rej(Incons)` `2.73°/8.68mm` | `Unreached` (`Good` `0.61°/1.05mm`) | — | — |
| **`3c` PlaneCut+Iso `S1` only** | `184632, 335321, 291861` | **`S2, S3` (`S1` failed)** | `Tree Good` `0.34°/0.54mm` | **`Rej(Incons)` `Good` `4.02°/14.20mm`** | **`cand0` `0.09°/0.53mm`** | **`Good` `cons=true` `0.22°/1.39mm`** |
| `3d` Bare PlaneCut all 3 (`origin/dev`) | `145927, 333953, 291861` | **`S2` only** | `Rej(Incons)` `2.73°/8.68mm` | `Unreached` (`Good` `0.92°/2.21mm`) | — | — |
| `3e` `0.3.0` sim (`S2` GridCut, `S3` Table) | `184632*, 333953, 291861` | `S2, S3, S1` | `Tree Good` `0.52°/0.91mm` | `Tree Good` `0.92°/2.21mm` | `0.02° / 0.06mm` | `Good` `0.19°/0.54mm` |
| `4a` Outliers (`k=5, 3.0`) all 3 | `184540, 334966, 291078` | `S2, S3, S1` | `Tree Good` `0.05°/0.08mm` | `Tree Good` `1.95°/3.34mm` | `0.17° / 1.10mm` | `Good` `1.18°/2.02mm` |
| **`4b` Outliers (`k=12, 3.0`) all 3** | `184512, 334872, 289211` | **`S2, S3` (`S1` failed)** | `Tree Good` `0.32°/0.55mm` | **`Rej(Incons)` `Good` `1.38°/6.46mm`** | **`cand0` `0.14°/0.92mm`** | **`Good` `cons=false` `0.38°/2.00mm`** |
| `4c` PlaneCut+Iso + Outliers (`5, 3.0`) | `145118, 330652, 290241` | `S2, S3, S1` | `Tree Good` `0.84°/3.04mm` | `Tree Good` `2.19°/3.81mm` | `0.32° / 2.09mm` | `Good` `0.26°/1.72mm` |
| **`5a` Remove Strays all 3 raw** | `184467, 332272, 292672` | **`S2, S3` (`S1` failed)** | `Tree Good` `0.30°/0.53mm` | **`Rej(Incons)` `Good` `1.80°/10.01mm`** | **`cand0` `0.09°/0.56mm`** | **`Good` `cons=false` `0.10°/0.68mm`** |
| `5b` Remove Strays `S1` only | `184632, 335321, 292672` | `S2, S3, S1` | `Tree Good` `0.34°/0.54mm` | `Tree Good` `0.89°/2.29mm` | `0.25° / 1.54mm` | `Good` `0.29°/1.35mm` |
| **`6a` Downsample `0.8 mm` all 3** | `90312, 126647, 105610` | **`S2, S3` (`S1` failed)** | `Tree Good` `0.15°/0.25mm` | **`Rej(Incons)` `Good` `3.61°/6.34mm`** | **`--detail-ds`: pass/fail** | `Good` `179.31°/221.49mm` |
| `6b` `whole_scene = true` (tables kept) | `683528*, 642638*, 292742` | **`S2` only** | `Rej(Incons)` `0.55°/97.31mm` | `Rej(Incons)` `Fair` `116.8°/280.9mm` | — | — |
| `6c` Bundle clouds (`S2, S3, S1`, ref `S2`) | `184439*, 334660*, 292742` | `S2, S3, S1` | `Tree Good` `0.34°/0.67mm` | `Tree Good` `0.40°/1.23mm` | `0.09° / 0.53mm` | `Good` `0.15°/0.79mm` |
| `6d` Bundle clouds (`S3, S1, S2`, ref `S3`) | `334660*, 292742, 184439*` | `S3, S1, S2` | `Tree Good` `0.34°/0.68mm` | `Tree Good` `0.40°/1.23mm` | `0.09° / 0.53mm` | `Good` `2.14°/6.24mm` |
| `6e` Bundle `S2+S3`, `S1` Outliers (`5, 3.0`) | `184439*, 334660*, 291078` | `S2, S3, S1` | `Tree Good` `0.34°/0.67mm` | `Tree Good` `1.42°/3.95mm` | `0.03° / 0.06mm` | `Good` `0.21°/1.24mm` |
| `6f` Bundle `S2+S3`, `S1` Strays | `184439*, 334660*, 292672` | `S2, S3, S1` | `Tree Good` `0.34°/0.67mm` | `Tree Good` `0.85°/2.39mm` | `0.03° / 0.18mm` | `Good` `0.15°/0.76mm` |
| `6g` `S1` GridCut `+2/+5/+10 mm` (`S2,S3` PC) | `145927, 333953, 287k/276k/263k` | `S2` only (`S2→S3`) | `Rej(Incons)` | `+2/+5 Good cons`, `+10 Fair 69°/127mm` | — | — |

\* `support = None` (`Isolate Object` / `whole_scene`). Note also that in every failing `S3↔S1` case (`3c`, `4b`, `5a`, `6a`), `--detail` showed `best` had `agr` against truth of `0.04–0.14° / 0.28–0.92 mm`, `wall = true`, and `fine.conflict = 0.019–0.048`.

---

## 5. Proposed fix and risks

1. **Bidirectional ICP verification of `best` in `align_robust` (`crates/scancraft-align/src/global.rs`, around line 418)**:
   - Right after `candidates` is settled (`global.rs:340`), `symmetry` (`global.rs:396-403`) already refines each candidate in the opposite direction (`tgt_thin` onto `source_plane` seeded by `t.inverse()`), yet `best` itself (`candidates[0]`) is judged against raw unseeded reverse RANSAC runs only.
   - **Proposal:** When `!consistent` (`both_directions == true`) and `best.verdict() == Verdict::Good`, run one reverse fine ICP pass (`align(&tgt_thin, &source_plane, best.transform.inverse(), &gates, 10)`) from `best.transform.inverse()`. If reverse ICP stays within `(max_rotation_deg, max_offset_mm)` of `best.transform` AND scores `Good` with `wall=true` or low fine conflict (and no rival passes `ambiguity_ratio`), either insert that twin into `candidates` or expose a `verified_reverse` flag that `graph.rs:115` accepts with an ambiguity/check note (`align_all` still validates cycle closures across any closed loops at `graph.rs:333-341`).
   - **Alternative / complementary:** In `graph.rs:115`, keep `require_consistent` strict for `Fair` / weak edges, or also allow `Good` edges where `agreeing >= 2` (`S3->S1` has `2–3` agreeing forward runs) and forward + reverse `Quality` on `best` are both `Good` (`best.verdict() == Verdict::Good`, which already checks both forward and reverse `Quality` at `global.rs:203-205`) and `fine.conflict <= 0.1` once reverse ICP confirms `best` is a true local minimum of both directions.
   - **Risk:** Relaxing `!consistent` without symmetry/rival checks could let a false positive on a truly ambiguous/flat part enter the spanning tree; keeping symmetry probing + reverse-ICP convergence + `verdict == Good` guards against that (a flat wrong pose drifts or hits `ambiguity_ratio` during symmetry probing). Verify against `scancraft-align` unit tests and `real_data.rs` on S1/S2/S3 (raw and all failing Clean variants `3c`, `4b`, `5a`, `6a`).
2. **Make `VoxelFilter::filter` deterministic (`crates/scancraft-fusion/src/voxel.rs:52`)**:
   - Collect `(key, value)` from `grid` and sort by `key` (`(i32, i32, i32)`) before building `out`. Zero geometric downside, negligible cost, eliminates process-to-process randomness after `Downsample`.
3. **Minor UI/Clean findings (separate follow-ups, low risk)**:
   - When `Plane Cut` falls back to grid (`plane_cut.rs:728`), compute `grid_z` over the scoped targets (`plane_targets()`) rather than all shown passes (`self.data_bbox()`).
   - When `Isolate Object` removes a table on an uncut pass (`app.rs:3138`), keep or avoid erasing a real detected `support` plane solely because `object_set = true`.
