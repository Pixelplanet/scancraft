# Align: a wrong turn that reads Good

Date: 2026-12-29/30. Branch: `agent/align-honest`, from `b6dcdba6`. Crate: `crates/scancraft-align`
(`src/global.rs`, `src/outline.rs`). Not merged.

When two passes of a nearly symmetric part each miss one end, the part turned by 180 degrees can overlap
more than the right placement does: the two cut ends then lie on each other. Align took that placement and
called it Good. It now says "ambiguous" more often in this case. It does **not** find more right
placements, and most of the wrong Goods on new cases stay (section 3).

## 1. Measuring it

`examples/align_honest` builds small parts (tray, tray with a drain, box, plate, bar, bracket, disc, mug,
and a plain tray and cup that really are symmetric) with a small raised mark or hole, scans them in two or
three passes with 0.02 to 0.15 mm noise, sometimes on a strip of table, and cuts the end off some of the
passes after the scan. It runs `align_robust` on pairs and the same Align All as `real_data_scraper` on three
passes, and counts what the app would show. Right means within 1 degree and 1.5 mm RMS; a turn that leaves
the part unchanged is right too.

    cargo run --release -p scancraft-align --example align_honest -- work 0 240 > before.json
    cargo run --release -p scancraft-align --example align_honest -- report before.json after.json

`work` and `held` are two separate series. The rule was built on `work` 0-239. Earlier versions of it were
also run on `held` 0-239, so only 240-479 of both series are quite unseen: they were run once, with the
final rule.

## 2. What changed

- **A tie on the shared surface is a doubt.** Below the usual ratio (0.7 of the best score) the strongest rival
  still makes the result ambiguous when the best placement covers at least 80 % of both passes, the
  rival at least 30 %, and the rival fits what it covers as closely (RMS within 5 %, no more conflicts in
  fine detail). `tied_on_shared_surface`.
- **The rival has to be Good itself.** Without this, a flat patch that can slide along the other one counts as a
  tie: on the first 480 cases the rule then cost 11 of 97 right and Good placements their Good (plates half a turn
  round, mugs with the handle on the wrong side); with it 3 of 97.
- **It has to keep to the ends of the part.** A quarter turn of a flat plate pushes one pass past an edge that
  the other has seen. That is no tie (`Silhouette::keeps_ends_better`; test
  `a_quarter_turn_does_not_unsettle_a_notched_plate`).
- **Openings settle a turn only by number.** The best placement could clear a rival because less opening area
  was left over. Between two turns of the same face it now also has to match more openings. Two faces of a
  wall against a fold are still judged by area (`openings_rule_out`).

## 3. Results

640 passes per 480 cases (pairs count once, three scans twice). "Before" is `b6dcdba6`.

| Cases | wrong and Good | right and Good | right, Good lost | right, Good gained |
| --- | --- | --- | --- | --- |
| `work` 0-239 (built on) | 4 -> 1 | 53 -> 52 | 1 | 0 |
| `held` 0-239 (chose one condition) | 3 -> 1 | 44 -> 42 | 2 | 0 |
| `held` 240-479 (new) | 2 -> 2 | 57 -> 58 | 1 | 2 |
| `work` 240-479 (new) | 7 -> 6 | 49 -> 48 | 1 | 0 |
| all | 16 -> 10 | 203 -> 200 | 5 | 2 |

- **On new cases it catches 1 of 9.** The goal, at least half of the wrong Goods gone on unseen cases, is
  not met. Five of the eight that stay are pairs, where the candidates are recorded. In four of them the right
  placement is not among Align's candidates at all, so there is nothing to compare with. In the fifth it is
  there, and the outline check speaks against it (58 mm² at 0.15 mm noise).
- Five of 817 right placements lost their Good (0.6 %, limit 2 %).
- One pass of a three-scan case ended up wrong instead of right, one right instead of wrong. Neither was
  Good before.
- Time: 10 812 s before and 10 868 s after, summed over all cases (0.5 % more, limit 10 %).
- The published Revo sets (`real_data`, `_trim`, `_wall`, `_scraper`, `_flip`: 16 tests) pass, with the same
  numbers as before, line by line.
- The owner's own scans (a bent shell in three passes, a game controller by hand and on the turntable):
  same poses, same verdicts.

## 4. Open

- **Find the right placement in the first place.** After a half turn about the part's own axis the right
  position is also moved along the part by the length of the missing end. The search does not try that. This is
  what would help the remaining cases.
- Below the ratio only the strongest rival is looked at; a weaker one that ties is not reported.
- The app's sentence "another placement fits almost as well (35 %)" sounds odd when the doubt comes from a
  tie on a smaller area.
- An ambiguous result also switches off the confirmation by reverse ICP. That is the documented rule and was
  left alone.
