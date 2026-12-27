# Hand-turned object: a slip in a fast turn no longer leaves a second surface (2026-12-27)

Branch `agent/combined-1227`. Hybrid HD, AI mask on ("track only the object"), scanner standing still, the object turned by hand.

## What was wrong
In some live runs a part of the object was fused 15-27 degrees off. It looked like a wrong place taken after a loss. It was a slip in
normal tracking: when the object is turned fast, two or three pictures in a row are placed a few degrees short each, and the object is
followed there. The place fits, but with about twice the usual residual (0.35 -> 0.73 -> 0.84 mm in both recordings where it happened).

## What the tracker does now
`Doubt` in `crates/scancraft-slam/src/recovery.rs`, only when the object alone is tracked:

- A place is doubtful when it fits 1.6 times worse than usual (median of the last 20 fits) and is turned more than 5 degrees from the last one.
- Doubtful pictures are followed, not stored and not fused, as in the trial after a longer loss.
- The doubt ends when the median of three residuals is back within 1.25 times the usual one.
- If that does not happen within 20 further pictures, the place is given up. The tracker goes on from the last sure place and searches as after a loss.

## Measured
Two private recordings (1 116 and 1 181 pictures), judged against Track Again on the full recording. "Wrong" is more than 8 degrees or 10 mm off.

| | Pictures | Placed right | Placed wrong | Kept right | Kept wrong | Lost |
|---|---|---|---|---|---|---|
| Color, live at scanner speed, 8 runs, without | | 4 474 | 24 | 3 245 | 21 | 1 246 |
| Color, live at scanner speed, 8 runs, with | | 4 857 | 2 | 3 526 | 0 | 993 |
| Color, replay of the ten worst earlier runs, without | same | 4 334 | 18 | 3 045 | 9 | 1 204 |
| Color, replay of the ten worst earlier runs, with | same | 4 289 | 15 | 2 952 | 0 | 1 249 |
| Feature, live at scanner speed, 6 runs, without | | 4 237 | 8 | 3 213 | 6 | 641 |
| Feature, live at scanner speed, 6 runs, with | | 3 960 | 4 | 2 977 | 1 | 810 |
| Feature, replay of six of these runs, without | same | 4 114 | 7 | 3 045 | 5 | 751 |
| Feature, replay of six of these runs, with | same | 4 122 | 7 | 3 055 | 4 | 724 |

Live runs differ from one another (which pictures wait for the AI is a matter of time), so the difference in right pictures between the two
live rows of one mode is chance: with Color two of the runs without the rule went badly, with Feature one run with it stalled for 0.75 s and lost
the object there. On exactly the same pictures the rule costs about 3 % of the kept ones with Color and nothing with Feature, which slips less.

The limits were chosen on the ten replays and on the saved poses of 36 earlier live runs. The live runs above are new.

## Tried and left out
- **Searching the whole object as soon as a place is doubtful:** a better place was found in 1 of 14 such pictures.
- **Ending the doubt only at 1.15 times the usual residual:** 1 % fewer right pictures kept, none less wrong.

## Tests
`return_tests.rs`: `a_place_that_suddenly_fits_worse_is_not_stored`, `a_place_that_stays_doubtful_is_given_up`. Both fail without the rule.

## Open
- A turn to a side never seen also fits worse at first. Its pictures are held back, the new side gets no model, and the object is lost more easily there.
- Not tried with the scanner.
