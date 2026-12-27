# AI Object: easier to reach and use, 2026-12-27

The owner's wish: "better integration of the AI object segmentation, especially now that you have tested and
optimized it a bit; more userfriendly to reach and use". Built on `agent/ai-easy` in two parts: the shared name and
Clean, then the Scan stage. Texts: `docs/architecture/ui-wording.md`. What was left for later: open-issues 4.22.

## Result

- One name, one icon and one dialog on both stages: **AI Object**, **AI Models**. Figures and engine words (match,
  IoU, model sizes, what the AI runs on, raw errors) are in a closed **Details** fold.
- **Clean:** one click on the object instead of click, "Propagate", "Apply". Everything that goes is red before Keep
  Object deletes it.
- **Scan:** a choice **Capture: Everything / Only the Object**, and a large colour picture to click the object in.
- What is captured did not change: the same frames are left out, with the same masks and poses. No tracking, mask or
  fusion code was touched; the only change below the interface is the size of the picture the live preview sends to
  the window while the large picture is open. Only Clean's voting changed (a picture in which the object was not found
  has no vote).
- **Checked with stand-ins for the AI models and with the simulated scanner only.** The real models, a graphics card,
  a real scanner and the app window were not used.

## What changed on Scan

| Before | Now |
| --- | --- |
| The ribbon button opened a card with a checkbox; it looked pressed for either | Pressed means on. Off: turns it on and opens the card. On with the card closed: opens it. On with the card open: turns it off. Grey with the reason without a scanner or a colour camera, before any download |
| The checkbox alone did nothing visible: Record colour, the colour view and the live preview were separate steps | Choosing Only the Object shows the colour picture, starts the live preview and switches Record colour on when only that was missing (with a notice) |
| A setup that cannot do it was explained in the card only | A row "Capture" in Scan Setup and in the card, with the reason and one button when one change is enough (Record Colour, Use Handheld, Use Full-field HD). The setup summary ends with "only the object" |
| The object was clicked in the small Camera View | A large picture over the 3D view: "Click the object, or drag a box round it", then the green object with Done and Choose Again. A switch Object / Not the Object for the mouse alone. It opens by itself only before a capture and never covers the ribbon, the alert, the pill or the card |
| The dock said "click the object" also when it was found | One state behind dock, card, picture caption and alert: choose, getting ready, looking, chosen, found, lost |
| An object lost during a capture: "click it again" in the small view | The alert has Choose Again, which opens the large picture; until the next click the old object is still looked for |
| A pass did not say what was left out | "Capture stopped · … · 120 frames left out: 80 while the object was lost, 40 before an object was chosen", also in the Pass finished strip; a pass without any point says why as a warning |
| The chosen object outlived the project and the scanner | It ends with a disconnect, another tab or an opened project. Between passes of one project it stays ("Same object as the last pass") |
| Installing from Scan was refused while the live preview ran, which starts by itself | The preview is stopped for the job and started again. After the install the app goes on: Clean's tool starts, Scan asks for the click |
| The AI Models dialog could not be reached once everything was installed; Remove deleted at once | "AI Models…" at the end of both cards; Remove asks first |
| No word about a computer without a suitable graphics card | Both cards say that the AI runs on the processor, and that a scan of only the object may then capture nothing |

The code is in `app_only_object.rs` (the choice and what is said about it) and `ui_ai_choose.rs` (the row and the
large picture); the changes in the large files are calls into these two.

## What was checked

- **The whole app suite** on the finished code: 1113 passed, 3 failed, 41 ignored (Windows, 12 threads, 798 s). The
  three are tests of Check Pass, which this branch does not touch; run without the others (3 threads) all three pass.
  Those tests are unstable on this PC without this branch as well: the `check_pass` group, two runs each, had 1 and 5
  failures of 33 on the commit the branch started from (65bf4411) and 3 and 4 on this branch, other tests each time.
  Two of the three also failed there; `round2_discard_result_closes_the_tab` was not seen to fail there. Two runs
  each are a small sample.
- The new Scan tests (27 in `only_object_tests.rs`, one in `worker.rs`) run the app headless with the simulated
  scanner: ribbon presses, the reasons and their buttons in four setups, the large picture at 1440 × 900 and at the smallest window (1100 × 680),
  with and without the card and during a capture, clicks in it down to the point the AI gets, the texts of dock, card,
  picture and alert in six states, a capture that loses the object, and the end of the choice.
- **The layout was drawn off screen** at both window sizes with the simulator's colour picture and looked at: choosing,
  chosen, lost, choosing again during a capture, Scan Setup in three modes, AI Models. Found and fixed: the Camera
  View's resize grip lay on top of the large picture in the small window; the "No scan data" hint looked out behind it;
  the card had another icon than the ribbon; with Cross Lines the Capture row said "Only the object you click is
  captured." beside "The next pass is captured whole", and More settings said the reason a second time.
- `ai_pack.rs` now refuses every download, installation and removal in a test build: a test that presses these buttons
  can no longer reach the models installed on the PC it runs on.

## Review fixes

An independent review of the branch had seven findings. All seven were real and are fixed; each fix has a test that
fails without it.

| Finding | Now |
| --- | --- |
| **Save during a run of AI Object was thrown away without a word** (Save was no longer grey, the save found the job slot taken, and the project counted as "saving" from then on) | Save is grey while the run goes on, as during any other job, and a save asked for another way says "Not saved: another operation is running". Other tools still stop the run |
| "Not the Object" stayed switched on when new models made the app forget the object: every click in the large picture was ignored | Whatever forgets the object also sets the switch back to Object |
| On a lost object the tooltip of Choose Again said that nothing is captured until the next click | The behaviour stays as decided (a lost object is looked for until the next click); the tooltip says so |
| Choose Again did nothing on a lost object while the large picture was open | The picture does not offer it then, and the card's button is grey with the reason |
| After an install started from Scan the warning about missing faster models was replaced by "AI models installed" | The warning is said, also when an installed folder did not hold them, and the card on Scan keeps saying it |
| "Same object as the last pass" stayed after that pass was deleted | Only while the pass is in the project; Undo brings both back |
| Without the models and in a setup that cannot use them, the card said "captured whole" and "nothing is captured" at once | What happens to the pass comes first: "captured whole", and that the models are not installed |

Whole app suite after these fixes: 1120 passed, 2 failed, 41 ignored (Windows, 12 threads, 904 s). The two are Check
Pass tests (`continued_pass_pictures_move_with_their_own_sessions_frames`, `colour_pictures_move_with_their_frames`),
code this branch does not touch; run alone (2 threads) both passed three times out of three.

## Open

- **Never used in the app window.** The still pictures above show neither movement nor how clicking and dragging in the
  live picture feels. In a 1100 pt wide window with the card open the large picture covers the right part of the Camera
  card (its sliders) until it is closed, and the setup line in the dock is cut before "only the object" (whole in its
  tooltip; the dock's last line says it).
- **Real models and a real scan.** How well the live preview keeps up with a picture of the camera's full width, also
  over Wi-Fi, was not measured. The AI gets the camera's picture as before.
- **On a computer without a graphics card** the message rests on what was loaded last, or on whether DirectML is
  there; it was not tried on such a computer.
- **Clean's 3D view** (only the tool's pass shown, merged model and mesh hidden) still has no test of its own.
- Decided for later: clicking the object in the 3D view, a proposed object without a click, taking the object over to
  the next aligned pass, a download with its own progress and Cancel, Try Again on the processor.
