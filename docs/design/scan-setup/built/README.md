# Built Scan Setup dialog: screenshots (2026-12-10)

Taken with the real app (`scancraft --mock --mock-modes pop4 --auto ...`, simulated POP 4 table,
software rendering), at 1440x900 and 1100x680. Colours reduced with pngquant to stay small.

| File | Shows |
| --- | --- |
| `01-setup-empty-*` | The dialog opened on a fresh session: recommended start, Tracking tiles (Feature chosen) and the scan modes with their reasons and fixes, About this mode, the setup summary in the footer |
| `02-setup-marker-crosslines-notice-*` | Shiny / metal chosen through the fix on a greyed tile: the notice says scan mode moved to Cross Lines and tracking to Marker, the depth window changed (no Reset: that notice has nothing to go back to) |
| `03-setup-global-marker-*` | Global Marker: map capture / import (step 1), the map to track against (step 2), the footer says "No map chosen: builds one while capturing" |
| `04-setup-no-scanner-*` | No scanner: the generic tiles, unjudged, with a notice and Go to Connect; Start Capture says why it is off |
| `05-pass-strip-after-pass-*` | The Scan card after a simulator pass: Pass finished strip, Continue This Pass / New Pass, Same Settings / Other Settings…, the next-pass row |
| `06-setup-while-capturing-1440x900` | The dialog opened during a capture (R20): everything locked, "Capturing · The setup is locked while a capture runs", Start Capture off with its reason |

Regenerate: build `scancraft`, then run each case as `size:<w>,<h>,wait:60,stage:scan,wait:20,scansetup,...,shot:<png>,quit`
(see the `--auto` step list at the top of `apps/scancraft/src/dev.rs`).
