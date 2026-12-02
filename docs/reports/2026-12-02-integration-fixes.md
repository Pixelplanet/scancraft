# Three fixes on the 2026-12-02 integration branch

Branch `agent/j-20261202-131026-22b6`, on the integration head `fdff74b` (the merged six branches
of `docs/reports/2026-12-02-integration.md` plus rim-slits-2). Nothing merged into `dev`/`main`.

> **Superseded in part:** a review of this branch found that the kept-side share of §1 refused a
> turntable with a small part and still accepted an object's top face with a larger bump on it;
> §1 below describes the first attempt. The rule was replaced by a beside-the-footprint test and
> the surgery margin of §2 now follows the cell — see
> `docs/reports/2026-12-02-integration-review-fixes.md`. The numbers in §1's table are the
> measurements of that first attempt.

## 1. Plane Cut took an object's own top face as the table (medium)

**Seen.** `scancraft --demo-project DIR`, Clean stage, only Pass 1 shown: Plane Cut said "Table
found (0.02 mm RMS)" on the block's flat top face (z = 20 mm) and the preview deleted 43 097 of
46 699 points — nearly the whole object.

**Why `find_table` accepted it.** The block has no table. Its top face is the largest plane;
the sphere standing on it (3 243 points, 6.9 % of the cloud) gives the `above` check its 1 % and
its `above_tall`, and the object's four sides lie below the plane. With the +Z up hint the side
rule keeps the plane facing up (the sphere's points above the face outnumber the few points
under its interior, `above_in` 3 243 against `below_in` 0), so the checks run on the face as
oriented. `below` then counts every point more than 2 mm below the plane — 30 472 of 46 699 — but
those are the block's sides, which project onto the top face's *boundary*: almost none is "under
its footprint" (`under = 0`), and the plane is flat (0.023 mm RMS). That is exactly the "desk
round a turntable" exception in `validate_oriented_table`, which replaces the "at most 25 % below"
limit with a much smaller "at most 5 % under the footprint". It was never a support: the object's
own body is below, not a desk.

**Fix** (`crates/scancraft-fusion/src/segment.rs`). The flat "beside it" exception now also needs
the kept side to hold at least `MIN_KEPT_SIDE_SHARE = 15 %` of the points off the plane
(`above / (above + below)`): a table has its object on one side and little on the other, a face of
the object has its body below it. The normal `below <= 25 %` clause is unchanged. With no table
found, Plane Cut already fell back to the grid (lowest shown point, +Z) and the card says "No
table found: the plane starts at the grid", so the demo pass now starts at the grid and deletes
347 of 46 699 points (0.74 %).

Measured shares of the accepted table (kept side / points off the plane):

| input | above | below | kept share | before | after |
| --- | --- | --- | --- | --- | --- |
| demo project block, top face | 3 243 | 30 472 | 9.6 % | **Table**, deletes 43 097 / 46 699 | **Grid**, deletes 347 / 46 699 |
| turntable R 60 on a desk, R 20 object | 6 045 | 12 317 | 32.9 % | Table | Table |
| turntable R 100 on a desk, R 25 object | 9 545 | 19 601 | 32.7 % | Table | Table |
| turntable R 100 on a desk, R 40 object | 24 681 | 19 601 | 55.7 % | Table | Table |
| disc R 100 under a 40 mm box, 25 mm ring of table | 7 913 | 27 935 | 22.1 % | Table | Table |
| Revo S2 raw scan | 193 213 | 174 | 99.9 % | Table | Table |
| Revo S3 raw scan | 378 048 | 0 | 100 % | Table | Table |
| Revo S1 raw scan | — | — | — | grid | grid |

The documented cases stay: a board or turntable top with something standing on it is still the
table (the closest measured case, the 25 mm disc, keeps 22 % of the points off the plane on the
kept side), and a plate on a table still resolves to the lowest flat surface (its own path is
unchanged). A support whose object is under 15 % of the scan (a small part on a large desk in
view) is now refused as a table; Pick Surface still sets the plane there. That limit is noted in
`docs/architecture/clean-step.md` §3.2 and §3.5.

**Tests.** `segment::tests::find_table_refuses_an_object_face_with_its_own_body_below_it`: a
120 x 90 x 60 block with a 20 mm bump and no table is refused (with and without the up hint), and
the same block on a desk still finds the desk. App test
`the_demo_project_pass_has_no_table_and_plane_cut_keeps_almost_all_of_it`: opens the real demo
project, shows only Pass 1, and asserts the start is not a table, the status says "No table
found", under 10 % is deleted (347 of 46 699) and over 90 % is kept.

## 2. "Close tunnels" ignored the places marked to keep open (low)

`cut_keep_open` cuts the marked bores out of the solved indicator before extraction; the optional
handle surgery (`solid::surgery::reduce_genus`) then looks for small unmeasured tunnels and caps
them, but did not know the kept-open sites. A kept bore is unmeasured — its wall is the solve's
invention — so the surgery's own measured-share guard can let it through; the status could then
say both "1 place kept open" and "1 tunnel closed" while the marked bore was gone.

**Fix.** `reduce_genus` now takes the kept-open sites and the cylinder half-length (wall +
`KEEP_OPEN_REACH_MM`); `KeepOpenSite::cut_reaches` says whether a ball cut of a given radius at a
candidate centre reaches the kept cylinder (radius, axis and half-length, plus
`KEEP_OPEN_MARGIN_MM = 0.5`). Such candidates are not attempted and are counted in the new
`SurgeryReport::skipped_keep_open`. With no kept-open sites the solid is unchanged.

**Test.** `solid::tests_openings::the_handle_surgery_leaves_a_kept_open_bore_alone` (both
`keep_open` and `surgery` set, the measured-share guard lifted so it cannot be the reason): the
kept bore stays open (genus 1), no surgery cut is kept and 4 candidates were skipped near the
site. The same surgery on the same mesh with no kept-open site closes the invented bore (genus
1 → 0), so the skip is what keeps it open and not a detector that fails to find it.

The sentence in `docs/reports/2026-12-02-integration.md` ("their combination … is covered only by
the mesh crate's unit tests") was wrong: no test covered it. It now says so and points here.

## 3. The kept-open status reported the wrong reason (low)

`app::kept_open_message` said every mark that cut nothing "lies outside the solid", but
`cut_keep_open` also skips a mark with no usable axis (no normal, radius not above zero, or not
finite). `cut_keep_open` now returns one `KeepOpenOutcome` per mark (`Cut`, `NoAxis`,
`NoMaterial`); `SolidReport` carries `keep_open_no_axis` and `keep_open_no_material`, and the app
reports the real reason: "1 mark lies outside the solid" for no material and "1 mark could not be
cut" for no usable axis, both when nothing was cut and in the "N of M" line. Wording is in
`docs/architecture/ui-wording.md` §4.

Tests: `the_kept_open_status_counts_the_places_that_were_cut` and
`the_kept_open_status_gives_the_reason_when_the_mark_has_no_usable_axis` cover all combinations
(none cut, some cut, both reasons together, 1 and 2 marks, no marks).

## Verification

- `cargo test --release -p scancraft-fusion -p scancraft-mesh -p scancraft -j3`: 497 passed,
  0 failed, 9 ignored (54 fusion, 159 mesh, 283 app unit tests and the 1 test of
  `apps/scancraft/tests/e2e_pipeline_test.rs`). No compiler warnings.
- `cargo test --release --workspace -j3` on the final tree: 862 passed, 0 failed, 22 ignored,
  exit 0, no compiler warnings (the integration head's 858 plus the four new tests).
- `synth_plane_cut` on all 30 synthetic scenes (16 checked passes, three margins, the shifted
  grille): `16 of 16 passes pass` before and after; `results.txt` is byte-identical and
  `results.json` differs only in the timing fields.
- `synth_plane_cut --real` on the three Revo scans (`SCANCRAFT_ALIGN_DATA` set, the shared
  `revo-shell-v1` set): kept points identical before/after — S1 291 857 (grid start, deletes
  880), S2 185 472 (table, 448 336 inliers, 0.255 mm RMS), S3 335 152 (table, 242 232 inliers,
  0.116 mm RMS). These are the numbers the brief gives as current.
- `make_solid_of_the_revo_scans_end_to_end` (`SCANCRAFT_ALIGN_DATA` and `SCANCRAFT_SOLID_OUT`
  set): passed, genus 10, 1 component, 2 623 838 triangles, watertight, volume 213 061.6 mm³,
  wall median 3.018 mm — the same solid as before (the surgery and kept-open sites are off by
  default).
