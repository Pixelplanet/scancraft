# Status documents refresh (2026-12-03, chain docs-refresh)

Branch `agent/j-20261202-225250-4c4e`, based on `agent/integ-1203` (`018e9e0`). Task: bring
`docs/open-issues.md`, `docs/HANDOFF.md` §1 and §5-6, the session log at the end of `AGENTS.md`,
and `docs/README.md` up to date with the reports of 2026-11-29 to 2026-12-03 and the commits merged
into this branch. Documentation only; no code changed.

Sources: `git log` on this branch and the reports under `docs/reports/`. Every claim below names
the report or commit it comes from. Where a report did not verify something, the text says
"unverified" instead of guessing.

## What was out of date

* `open-issues.md` was written on 2026-11-24 and listed as open many items that later reports
  fixed: the Clean step's P0/P1/P4/P8, the mesher's holes and slots, marker-site fills, fine
  relief, alignment ambiguity, the plane-cut table heuristics, several UI faults.
* `HANDOFF.md` §1 still ended at the 2026-12-02 status note (branches waiting for a merge), and
  §6 said "USB is not implemented".
* The `AGENTS.md` session log had no entries for the icon suite, USB phases 0-2, the AI tool
  catalogue, the scanner guide, the evaluation coverage work, UI round 3, or several 2026-12-01/02
  pool branches.
* `docs/README.md` listed the new scanner guides and the AI tool catalogue (added by the
  scanner-guide job) but still called `usb-transport.md` "Plan only" and had no report index.

## What changed (this branch)

1. **`docs/open-issues.md`** — a dated "State on 2026-12-03" overview (10 open items ranked by
   user impact) at the top; done items marked "done (date, report)" and their long finished
   sections shortened to a heading plus 2-3 lines, headings kept so links still work; partly done
   items say what is left; new open points from the recent reports added under the right sections
   (2.7-2.9, 3.5, 4.3-4.6) with the report as source. Numbering unchanged; long finished 4.1
   and 4.2 shortened to summaries with their report/commit links.
2. **`docs/HANDOFF.md`** — a 2026-12-03 takeover update at the top of §1 (what works end to end;
   what is new since 2026-12-02: USB phases 0-2, the installer and icon suite, the Plane Cut
   safety net, hole picking, the tunnel option, the AI tool catalogue, the scanner guide); §5
   gained the USB caveat; §6's USB bullet no longer says "not implemented" (phases 0-2 exist,
   phase 3 is the Windows binding).
3. **`AGENTS.md` session log** — entries for the icon suite and its installer wiring, USB phases
   0-2, the AI tool catalogue, the scanner guide, the evaluation coverage work, UI round 3, and
   the 2026-12-01/02 pool branches that had no entry.
4. **`docs/README.md`** — the USB row is no longer "Plan only"; the bring-up checklist has its own
   row; a report-index row points at `docs/reports/` with its trust level.

## Where the removed detail lives

The long finished text (open-issues 1.x, 2.2's cause list, 3.1-3.3, 4.1's design forms and step
notes, 4.2's review-fix list) is not lost: it is in this repository's history at `018e9e0`
(the base of this branch) and, for the technical findings, in the reports the shortened
sections now name. A reader who needs a specific old paragraph can run
`git show 018e9e0:docs/open-issues.md`.

## Verification

No builds were needed to change the documents. Claims were checked against the reports and, for
code-level statements, against this branch:

* `markers_on_surface` calls `scancraft_mesh::solid::marker_sites`
  (`apps/scancraft/src/app_project.rs:140-147`) — open-issues §2.7 item 2 is done.
* `find_table` has `MIN_BESIDE_SHARE` and the app calls `cut_deletes_its_body`
  (`crates/scancraft-fusion/src/segment.rs:415,517`, `apps/scancraft/src/plane_cut.rs:16`).
* `SolidConfig::surgery` is set from `solid_close_tunnels` and defaults off
  (`apps/scancraft/src/app.rs:246,4695-4700`).
* `GraphEdge` carries `ambiguity` and `reverse_check`, and the app shows the seeded reverse-ICP
  decision (`crates/scancraft-align/src/graph.rs:73-97`, `apps/scancraft/src/ui_panels.rs:105-129`).
* `implicit.rs::band_corners` still collects every point's corners into one `Vec` and dedups
  afterwards (`crates/scancraft-mesh/src/implicit.rs:1622-1636`), so open-issues §1.5 is still
  open.

No code was compiled or tested, which is what the brief asks for a docs-only job.

## Review fixes (run 2)

An independent review of `018e9e0..318219e` found four low-severity inaccuracies. All four were
re-checked against the reports and the code before changing anything; each holds, so each was
fixed. No done/open verdict changes.

1. **Test count (§2.9).** Was "workspace 864 passed" for the integration run; that figure is
   `2026-12-02-status.md:31` (a different branch). `2026-12-02-integration.md` gives 846
   (`:82`) and, after all merges, 858 (`:257`). Fixed to 858.
2. **Conformance kit count (§4.5).** Was "a broken fake per check (six)". The report lists 11
   checks with a broken fake each and 18 tests
   (`2026-12-03-scanner-guide.md:47-73`); "six" was review item 6's six detail-asserting tests.
   Fixed to "each of the 11 checks (18 tests)".
3. **Stale flat_vents claim (§2.8 item 2).** The refresh kept "on `main` flat_vents ... places
   nothing in Align All" but dropped the old "re-check after clean-iso". clean-iso was merged
   2026-12-01 and no later report re-measured it, so the text now says "not re-measured since
   clean-iso was merged", keeping the check open.
4. **"Fixed" on a still-open slot bias (§2.7 item 7).** 1.60 / 2.12 mm are the *after* values
   and are 0.1 mm too wide (`2026-11-29-mesh-holes.md:56-57`), cause not investigated (§2.5 item
   3). Removed "fixed"; the item now states the values and that the cause is open.

Minor (not counted by the review): `AGENTS.md` "Status / Next Steps" said USB "not built". Now
that phases 0-2 are merged, it says USB works in the driver library but is not yet wired into the
app (phase 3).

Verification: docs only, so no build or test run; each number was re-read in the report named
above.

## Assumptions and open issues

* Report dates are used as the date a fix landed; the merge commit on this branch is named where
  it matters. A few reports say "not seen in a window" (all sandbox work), and the docs keep that
  wording rather than claiming a GUI check.
* `docs/reports/2026-12-02-status.md` describes branches at 2026-12-02 (nothing merged at that
  moment). Since then they were merged, so the documents use the merged state of this branch and
  the status report only as a source for the USB facts and the open decisions.
* The USB branch was merged (`cb7d7af`); the status report's "not merged" line is superseded.
* Not touched: the "Branches" paragraph of `AGENTS.md`'s working rules (another branch changes it),
  and all code.

## Branch

`agent/j-20261202-225250-4c4e`; no PR opened.
