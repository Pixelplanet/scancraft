# Unsupported turntable tracking, second round

21 December 2026. Based on `1466540`. This extends the [first axis report](2026-12-20-turntable-axis.md).
The experiment used stored Hybrid HD passes with their recorded frame and colour pairing.
There was no new scanner capture. Images, raw inputs, traces and replay outputs remain private.

## What failed

A trace of the original tracker confirmed the lost-state bug on the controller and the round
object. After the first loss, the starting guesses changed from hint, axis and current pose
to hint and current pose. Re-location also searched earlier views. Supplying the missing
prediction alone was insufficient. A diagnostic unconstrained fit starting at that prediction
already matched the surface well on the first failure, but stepped off the model.

| Recording | First rejected frame | Inlier fraction | RMS mm | Off-axis degrees | Translation disagreement mm |
|---|---:|---:|---:|---:|---:|
| XC | 254 | 0.97 | 0.351 | 1.77 | 9.18 |
| C3 | 150 | 0.98 | 0.314 | 1.92 | 12.79 |

These frame numbers count processed views from one. The translation compares camera poses,
so a small angular error on the camera lever arm can give a large number. A second failure
showed up when validating the early keyframes. An axis acquired very late can leave too few
recent views in the new registration model. The pipeline now collects at least 12 degrees
of constrained motion before the swap.

## Changes and review findings

* **pose-1, pose-8, claims-8, regress-8.** The first fit solves a single point-to-plane
  rotation around the predicted line. Its Jacobian is the normal dotted with the tangential
  velocity of each transformed point. Weak angular evidence falls back to the existing
  candidates. The usual support, RMS, visibility and confirmation checks still apply.
  Prediction remains available through loss. Recovery slack includes 20% of predicted travel
  and is capped at 35 degrees. Duplicate and decreasing device times cannot update the rate.
* **claims-1, pose-10, claims-7.** Short screw pairs remain available. A narrow, well
  populated circular arc below the object can independently locate the pivot in the fixed
  camera frame. It needs measured rotation, a wide arc and agreement with the camera motion.
  A sufficiently broad flat layer below the rim can improve the normal. No radius or speed is
  supplied. A separate steady-motion fit uses long overlapping chords and checks that their
  rates agree. Overlapping chords count as one angular baseline. Reversing motion in the
  stationary test now actually crosses the short-pair threshold. The constrained fit avoids
  estimating six free parameters and then vetoing the resulting drift. It cannot repair an
  arbitrarily wrong axis after fusion.
* **claims-3, claims-4, pose-3, pose-9, regress-3.** A new pass without a trustworthy volume
  keeps one measured view on Stop or after 45 seconds of device time, with or without a gap.
  This can show stationary background once at its observed location. A Continue preserves the
  previous session instead. On timeout the status line reports that no more views are being
  added. The fallback is a partial scan. It cannot reconstruct unseen faces. Pending clouds and
  their registration samples stay out of project data and ordinary model rebuilds.
* **claims-2, claims-5, pose-2, pose-7, regress-1.** Only this session's pending views can be
  promoted. At a late support fix the supported region filters them. A dropped fit clears its
  pending views. An axis fit must pass its angular and translation tolerances and move the
  sampled surface by at most 1 mm on projection. The cropped model starts a new support
  history. Continue bounds both the crop and loop corrections to this capture.
* **pose-4, pose-5, pose-6.** The camera side determines headroom in either spin direction.
  Elevated cells determine the initial radius when there are enough of them. Before clipping,
  the pipeline looks for raised surface recurring in object coordinates over at least eight
  degrees and can extend the radius and height. This is a conservative heuristic. A surface
  visible only briefly or a stationary object touching the part may still be ambiguous.
* **pose-11, regress-7, pose-12.** Candidate matching starts at the current pose. A closure
  distributes the measured error from the last closed angle, leaving the closed prefix fixed.
  Both geometry and RGB use the same segment. The colour pose estimator restarts after a
  correction. RGB capture begins with verified geometry.
* **regress-2, regress-4, regress-5, pose-13.** Fine fusion rebuilds run in order with ordinary
  fusion jobs. The scan thread still prepares jobs and rebuilds the coarse registration map.
  The live view gets a replacement batch even if the UI queue was full. Ordinary rebuilds
  retain full stored samples and post-crop free-space observations.
* **claims-6, regress-6, pose-14.** The worker refreshes unsent RGB views from the recorder.
  It sends the latest absolute poses for the delivered suffix of the current session, so two
  corrections can coalesce without transforming an older session or correcting a view twice.
* **claims-9.** Checked the three guard cases in a separate checkout of `64f6b11`. Each
  tracked all 60 frames. Supported Feature and Color produced 21,946 and 22,023 points.
  Handheld Feature produced 46,744 and pose digest `261b4b198baaf904` on this Windows host.
  The original pool pin of 46,741 remains for non-Windows builds.

## Regression evidence

The dropout fixture retains a small valid depth patch. All 30 gap frames reach registration
and are refused. The original implementation lost 91 of 150 frames. The new one lost 31
including one confirmation frame and resumed on frame 91. The original pending-view test
also reproduced scenery returning on a rebuild. The static-wall test compares the retained
view with its original sensor samples. The late-surface fixture renders an additional raised
patch after the initial crop. Only the renderer and the assertions use simulator truth.

## Replay results

METRICS

## Checks

CHECKS
