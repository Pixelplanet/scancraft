# Marker line pieces: a suspect mode that keeps and flags what the rules distrust — 2026-12-22

Branch: `agent/j-20261222-075712-0e3e` (base: `dev`).
Related issue: [`docs/open-issues.md`](../open-issues.md) §3.6; the reject rules themselves are in
[2026-12-16-marker-line-pieces.md](2026-12-16-marker-line-pieces.md).

## 1. Problem

The 2026-12-16 rules reject what they distrust. On the owner's recordings that fixed one pass
(frames > 2 mm off 115 -> 10) but made another worse (7 -> 32, up to 17 mm): there the rules also
throw away thousands of detections of **real** stickers crossed by or next to a laser line
(peak >= 150, round), so known markers go unseen. Tuning thresholds does not separate the two:
round rejected candidates of the same peak and size (150-255, 1.9-3 mm) occur in passes with and
without false entries. So the rules are off by default and rejecting is not the answer.

## 2. The change: suspect mode

A third mode beside **off** and **reject**: **suspect**. Nothing is rejected; a candidate the rules
distrust is kept and **flagged** `suspect` (the rule is recorded in `DetectionTrace::suspect`).

- **Detector** (`crates/scancraft-markers/src/detect.rs`): `LinePiecesMode {Off, Reject, Suspect}`;
  `DetectorConfig.suspect_line_pieces`; `detect_markers` returns the **same list as with the rules
  off, bit for bit** (same order, same centres), each entry with its `suspect` flag. The old
  crossing pre-filter (peak >= 200, 3+ line arms) still drops in every mode — it is part of the
  rules-off detector, so the suspect list is exactly the rules-off list. Reject mode stays for
  comparison.
- **Stereo** (`stereo.rs`): a triangulated marker is suspect when either of its two detections is.
- **Map growth** (`tracker.rs`): a suspect detection is matched, tracked and used for the pose
  exactly like today when it fits a marker **already in the map** (it refines that marker at full
  weight — measured, §4). It must not **found or confirm a new** map marker:
  - a `Newcomer`'s suspect sightings update `last_frame` (the gap rule does not drop it) and are
    recorded in `seen_in` (they appear in the observations), but are **not counted** towards
    `new_marker_sightings` and **not averaged** into the position;
  - the **first map** of a pass (taken from a frame directly, and the pending frame) leaves suspect
    markers out while at least `fixed_min_inliers` (4) trusted ones remain; with fewer it is built
    as today (a laser mode needs a fixed pose to start at all);
  - every other map-entry path was checked: the Global Marker map capture runs the same tracker
    code, `split.rs` only moves already-vetted map markers, `seed_map` takes a finished map (no
    detections), `restart_map` clears the founded list, refinement adds nothing.
  - `FoundedMarker {id, frame, position, trusted_sightings, suspect_sightings}` records every join
    (`tracker.founded_markers()`) for the diagnostics.
- **Settings**: the per-pass field `marker_line_pieces` now records the mode (`off` / `reject` /
  `suspect`; an old `true` reads as `reject`), `capture.json` records `mode` + `requested`, and
  `SCANCRAFT_MARKER_LINE_PIECES` gains the value **`suspect`** beside `keep` (off) and `on`
  (reject). Old passes replay with their own recorded mode.
- **Default for new passes stays off**: `NEW_PASS_LINE_PIECES_MODE` in
  `crates/scancraft-pipeline/src/lib.rs` is the one constant the owner flips after checking his
  recordings (§5).
- **Diagnostics**: `examples/marker_line_pieces_replay` and `examples/marker_map_replay` take
  `--mode off|reject|suspect`; the map replay prints, per run, the map entries, the entries founded
  with their trusted / suspect sighting counts and join frame, and how many frames later a marker
  joins than with the rules off.

## 3. Tests

- `detect::tests::suspect_mode_returns_the_rules_off_list_bit_for_bit_apart_from_the_flag`: six
  synthetic scenes (rim comb, glue lump, crossed stickers, saturated crossings, relief arcs, small
  piece) — same length, same order, every field bit-identical apart from the flag; flag count =
  `trace.suspect` entries; never the old crossing rule; a rules-off (General-like) config gains
  nothing from the suspect override. Flags seen: `LineLevel` (rim pieces, lumps), `LineArms`
  (a 165 sticker over a 135 line; a 255 one over the same line stays trusted).
- `tests/line_pieces_suspect_pinned.rs`: the pinned rules-off scenes (copied byte for byte from
  `line_pieces_off_pinned.rs`, which is unchanged and still green) in suspect mode on all 14
  scene/setting pairs: bit-identical apart from the flag, and **reject mode drops exactly the
  flagged ones**, in the same order.
- `detect::tests::environment_suspect_switches_the_rules_to_flagging_in_detect_markers`:
  `SCANCRAFT_MARKER_LINE_PIECES=suspect` in a child process keeps and flags what `on` rejects.
- `tracker::tests::the_first_map_leaves_suspect_markers_out_while_a_fixed_pose_keeps_enough_trusted_ones`:
  4 trusted of 6 -> map of 4 (the 2 suspects out); 3 trusted of 5 -> old behaviour, map of 5.
- `tracker::tests::a_suspect_sighting_neither_founds_nor_confirms_a_new_map_marker` (hand-built
  detections, scanner moving 2 mm/frame): a candidate suspect in half its frames joins at frame 11
  vs 6 with the rules off (twice as late, 5 trusted + 5 suspect sightings recorded); one suspect in
  every frame never joins; a candidate trusted once, then suspect for 11 frames (longer than the
  10-frame newcomer gap), then trusted again joins on its 5th trusted sighting with all 11 suspect
  sightings recorded and **not averaged** into the position (its suspect sightings sat 4 mm off);
  every sighting, trusted or suspect, is in the observations.
- `tracker::tests::suspect_mode_tracks_real_stickers_while_a_sliding_line_comb_never_founds_the_map`
  (rendered POP 4 blue rig, 1280x1024 raw pairs, 28 frames, scanner moving 1.4-2.8 mm/frame): 8 real
  stickers (two crossed by a 135-peak laser line in most frames, not frame 0), a comb of 5 line
  pieces sliding into view along an edge, a new real sticker suspect in half its frames, one suspect
  in every frame. Numbers in §4.

## 4. Numbers (rendered end-to-end test, release)

| | rules off | suspect |
| --- | --- | --- |
| map entries at the end | 15 (8 real + **5 comb** + half + always) | 9 (8 real + half) |
| comb pieces that found a map entry | 5 of 5 (join frames 10, 12, 14, 17, 19) — the defect | **0** |
| max pose error vs truth | 0.277 mm (false comb matches pull the pose) | 0.048 mm |
| real stickers matched per frame | 8 of 8, every frame | 8 of 8, every frame (never fewer) |
| half-suspect new sticker joins | frame 20 | frame 25 (5 frames later; 5 trusted / 5 suspect sightings) |
| always-suspect new sticker joins | frame 25 | **never** (the trade-off, §5) |
| final position error of the 8 stickers | mean 0.003 / max 0.006 mm | mean 0.002 / max 0.005 mm |

Point 4 of the brief (should a suspect detection matched to a known marker get less weight when it
refines it): measured at full weight — the final sticker positions are as accurate as with the rules
off (0.005 mm max vs 0.006 mm; the suspect run is even slightly better because no false comb entry
perturbs the pose). **Kept simple: full weight, no change.**

## 5. How the owner checks it on his recordings

On the 9 private recordings (pass directories outside the repo), per pass:

```
cargo run --release -p scancraft --example marker_line_pieces_replay -- <pass dir> --mode suspect --csv out.csv
cargo run --release -p scancraft --example marker_map_replay -- <pass dir> --mode suspect
```

- `marker_line_pieces_replay --mode suspect` prints the same detections as `--mode off`, with the
  `SUSPECT` tag and the rule on each flagged candidate, and the CSV has a `suspect` column. Compare
  the flagged candidates with the real stickers: a real sticker crossed by a line is flagged but
  **still detected and tracked** (this is what reject mode lost on the top pass).
- `marker_map_replay --mode suspect` runs the pass twice (rules off vs suspect) and prints per run
  the map entries and every founded entry with its trusted / suspect counts, join frame, and the
  delay against the rules-off run. Expect: the 26 / 13 false on-part entries gone; no real marker
  lost; real markers that are suspect in some frames join later by about the number of suspect
  frames (the printout gives the exact delay per marker).
- **Known trade-off to look at:** a *new* real marker that is suspect in **every** frame never joins
  the map in suspect mode (it is still seen, matched and used once it is in the map some other way).
  On the recordings, check whether any real sticker is flagged in every frame it appears in; if one
  is, that pass needs either a trusted sighting of it (uncrossed frame) or the marker placed by hand.
- If the numbers are good, turn the mode on for new passes: set
  `SCANCRAFT_MARKER_LINE_PIECES=suspect` for a run, or flip the one constant
  `NEW_PASS_LINE_PIECES_MODE` in `crates/scancraft-pipeline/src/lib.rs` to `Suspect` (default stays
  `Off` until then). Old passes keep replaying with their own recorded mode either way.

## 6. Open

- The owner's check on the private recordings (§5) is the gate for any default change.
- Whether a suspect-every-frame real sticker needs a UI hint ("marker seen but distrusted by the
  line rules") is open; the diagnostics print it, the app does not show it yet.
- The flat lighter patch of §3.6 (not a line piece) is untouched by this change.
