# A turntable scan says when the scanner is too near or too far (2026-12-31)

Open-issues 4.29, second real case: the turntable's axis stood 248 mm from the scanner, the part reaches 86 mm out, and Hybrid HD measures
from 200 mm on. In every turn the part's near side left the range, after 28 s tracking followed a cup behind it, and the app said nothing.

## What it does
- `crates/scancraft-slam/src/still.rs`, `PartWindow`: once the axis is known and two windows of the turn were looked at, every height's
  reach (cells in which something turned past at 12 or more angles of 5 degrees) gives the least and the greatest depth the part comes to
  in front of the scanner. Depth, not distance: the scanner looks down on the turntable, so high things come nearer than low ones. The
  near side counts although it was never measured there, because it was seen when it stood beside the axis.
- More than 8 mm (plus the axis's own doubt) outside the pass's depth range: "Move the scanner about 4 cm back: part of the object is too
  near to measure", the same for too far, or "The object is too large for the depth window". It shows in the view and the status bar while
  it is so, and is the reason named when tracking is lost. It goes when the scanner has moved. The capture record gets it once, and again
  when the move grows. A replay prints it ("Depth window at device time ...").
- The centimetres are the least move that brings everything into range, not the best place. For Hybrid HD the middle of the turntable is
  best about 32 cm away.
- A desk that is seen round the axis is not taken for the part's edge: where something still goes on outwards from the reach, that height
  does not count (a second review found the false alarm: a 40 mm tube on a desk said "3 cm back" in 169 of 180 frames). A round base that
  stands still under the part cannot be told from a round part and still counts.
- "Too large" is said only when no distance would do; a part about as deep as the window is sent to its middle.
- Continue Pass says nothing before a frame of its own session is merged (the scanner may have been moved in between), and a lost part
  names the distance in the past tense: "the scanner was about 4 cm too near: move it back and let the object come round again".
- The line about what stands still around the part belongs to the scanner's present place: after a move it goes until the rule knows the
  surroundings from there, and then says that they go out when the capture stops (`StillOut`), because the live view cannot drop them.
- It changes neither tracking nor fusion, and handheld passes never say it.

## Real recordings (private, whole passes, headless replay)
| Pass | Depth of the part | Says |
|---|---|---|
| axis at 248 mm (the bad one) | 180-329 mm | "3 cm back" 15 s into the pass, 4 cm 1.5 s later |
| axis at 322 mm, cube beside it | 246-401 mm | nothing |
| ten good passes | 234-261 to 385-400 mm | nothing |

Poses are the same with and without it in all twelve.

## Tests
Scanner crate (simulated part and scanner): too near, too far, fits (three places), off the axis, too large, and the scanner moved back
during the pass (said after 22 degrees, gone after the move). App (simulator): the same through a whole capture, the texts, handheld silent.

## Not done
No live scan with it yet. **It speaks only while the platter cannot be seen** (`TurntableState::NoSupport`) and "Leave out what stands
still" is on, because only those frames are looked at (`pipeline/src/lib.rs`, `set_leave_out_still`): with a platter the scanner sees, a
near limit of 300 mm that cut 28 % of the simulated scene away was not mentioned (checked in the window). Next: look at the frames of
every turntable pass for the hint, without leaving anything out. A part that fills no 12 angles at its widest height (a thin arm) counts with what is next to it.

(Started by GLM-5.3 in a cloud sandbox, which took the distance to the axis instead of the depth and never took the message back; both
corrected here.)
