# Review fixes on the three integration fixes (2026-12-02)

Branch `agent/j-20261202-131026-22b6` (the branch of `2026-12-02-integration-fixes.md`). An
independent review of that branch found three problems; all three were checked and fixed. Nothing
merged into `dev`/`main`.

## 1. Plane Cut's table check refused a turntable with a small part (high)

**What the review found.** The kept-side share (`MIN_KEPT_SIDE_SHARE = 15 %`) that fixed the
table-less block also refuses a legitimate board/turntable whose part is small: on the crate's own
turntable scene (`turntable(100, 130, 25, 10)`, a 10 mm tall, R 25 part with the desk and the wall
in view) the kept side holds 14.1 % of the points off the plane, and a 30 mm tall part 14.7 %. That
is the case the brief required to stay ("a board/turntable with something 10 mm tall on it").

**Confirmed.** Replicating the scene generators gives the review's counts exactly (above/below
3 225/19 601 for that turntable, 14.1 %; 2 081/12 317 = 14.5 % for `turntable(60, 90, 10, 30)`),
and the old rule refuses both (`find_table` → `None`, plane starts at the grid).

**Fix.** The kept-side share is gone. The flat "beside it" exception now requires that **at least
25 % of the points below the plane lie outside its footprint** (`MIN_BESIDE_SHARE`, counted on the
stride sample): a support has its surroundings beside it, while the body of the object whose face
this is projects onto that face's own outline. Measured beside shares:

| input | beside | kept side (share off the plane) | old rule | new rule |
| --- | --- | --- | --- | --- |
| turntable R 100, desk, wall; R 25 part, 10 mm tall | 44 % | 14.1 % | **refused** | **table** |
| turntable R 60, desk, wall; R 10 part, 30 mm tall | 46 % | 14.5 % | **refused** | **table** |
| turntable R 100, desk, wall; R 15 part, 30 mm tall | 44 % | 14.7 % | **refused** | **table** |
| turntable R 100, desk, wall; R 25 part, 50 mm tall | 44 % | 32.7 % | table | table |
| plate R 100 on a table (20 mm ring), 40 mm box, h 25 | 34 % | 22.1 % | table | table |
| plate R 100 on a table, 40 mm box, h 3 | 67 % | 36 % | table | table |
| demo project's block (no table), sphere on top | 18 % | 9.6 % | grid | grid |
| table-less 90 x 60 block, 30 x 30 x 40 bump | 0 % | 24.5 % | **table (bug)** | grid |
| table-less 90 x 60 block, 50 x 50 x 60 bump | 0 % | 45 % | **table (bug)** | grid |
| Revo S2 / S3 raw scans | (few below) | 99.9 / 100 % | table | table |

The turntables and plates keep only what stands on them; the object faces are refused. A
turntable/board whose desk is barely visible (under 25 % beside) is still refused — documented in
`docs/architecture/clean-step.md` §3.5.

## 2. The kept-side share still accepted an object's own face (medium)

**What the review found.** The 15 % share only rejects when the kept side is a tiny minority, so
the reported bug returns whenever the thing standing on the flat face is somewhat bigger. Their
counterexample (a 120 x 90 x 60 block with a 30 x 30 x 40 bump, kept side 18.7 %) does **not**
reproduce in the code as shipped: on that scene the eroded "under the footprint" count is 2 517 of
42 920 (5.9 %), over `MAX_UNDER_TABLE = 5 %`, so the face was refused by that check, not the share.
The underlying weakness is real, though: **90 x 60** (the demo object's top face, whose cell
alignment keeps the sides out of the eroded count) with a 30 x 30 x 40 bump gives kept side 24.5 %
and the old rule **accepts it as a table**; 40 x 40 gives 31.1 % and 50 x 50 x 60 gives 45 %.

**Fix.** The beside rule of §1 refuses all of them (0 % beside) while keeping the turntables and
plates. The fusion test now covers the 20 x 20 (kept side a minority), 30 x 40, 40 x 40 and
50 x 60 bumps on that 90 x 60 block, each with and without the up hint, and asserts the same block
on a desk still finds the desk.

## 3. The keep-out margin of the handle surgery was not tied to the cell (low)

**What the review found.** `cut_keep_open` zeroes grid nodes inside the nominal cylinder, so the
extracted bore surface can lie about one band cell outside it. The surgery's fixed 0.5 mm margin
then no longer covers the bore at coarse cells (the Make Solid card goes up to 1.5 mm).

**Fixed.** `surgery::reduce_genus` takes the margin as an argument; `build_solid` passes
`max(KEEP_OPEN_MARGIN_MM, band cell)` (`keep_open_margin`). Two tests: the helper returns the floor
at 0.4 mm cells and the cell at 1.5 mm, and `KeepOpenSite::cut_reaches` skips a cut within the
widened margin and not within the floor (a 3.5 mm cut: 5.0 mm reach at the floor, 6.0 mm at a
1.5 mm cell), along the axis as well as radially.

## Verification

- `cargo test --release -p scancraft-fusion -p scancraft-mesh -p scancraft -j3`: 499 passed,
  0 failed, 9 ignored (54 fusion, 161 mesh, 283 app unit tests + 1 pipeline test).
- `synth_plane_cut` on all 30 synthetic scenes: `16 of 16 passes pass`; `results.txt` byte-identical
  to the branch before this change (`/tmp/plane-after/results.txt`).
- `synth_plane_cut --real` on S1/S2/S3: unchanged — S1 291 857 (grid), S2 185 472 (table,
  448 336 inliers, 0.255 mm RMS), S3 335 152 (table, 242 232 inliers, 0.116 mm RMS).
- `make_solid_of_the_revo_scans_end_to_end` (`SCANCRAFT_ALIGN_DATA` and `SCANCRAFT_SOLID_OUT`
  set): passed, genus 10, 1 component, 2 623 838 triangles, watertight, volume 213 061.6 mm³, wall
  median 3.018 mm — the same solid as before.
- `cargo test --release --workspace -j3`: 864 passed, 0 failed, 22 ignored (the branch's 862 plus
  the two new mesh tests), no compiler warnings. Run in the background because the rebuild after
  the fusion/mesh changes alone exceeds the 10-minute foreground limit; the log is at
  `/tmp/workspace-review.log` in the sandbox.

## Notes

- The beside share is a heuristic too, but it does not depend on the size of the part standing on
  the support: a part of any size leaves the support's surroundings beside it, and the side wall's
  point density does not matter (it lies inside the footprint).
- `reduce_genus`'s public signature gained a `keep_margin_mm` argument (callers: `build_solid` and
  the crate's own tests).
