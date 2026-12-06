# Task: a live AI mask that keeps up while scanning, and AI segmentation that is quick to use

For the second agent on the laptop. Written 2026-12-06 from `dev` `bd7ee2a`; every claim below has
file:line evidence on that commit, marked [inference] where it is not measured. The user's two
complaints: **the live mask while scanning** (it lags, leaks background, holds frames) and
**AI segmentation is too slow and clunky to use**.

Read first: `AGENTS.md` (worktree rule, public-repo rules, test data outside the repo, commit
author), `docs/architecture/merge-and-ai.md` (AI plan, §8 and the timing line at :216),
`docs/reports/2026-12-03-live-ai-mask.md` (how the live mask was built, what was never verified),
`docs/open-issues.md` §3.4 and §4.6.

**Before you start:** do step 1 of `docs/tasks/2026-12-06-ui-residues-flaky-tests.md` (a small
test-only fix). Without it full workspace test runs fail at random and you cannot tell your own
breakage from the flake.

## Rules for this task

- Own worktree and branch: `git worktree add ../scancraft-ai-live -b agent/ai-live-mask origin/dev`,
  own `CARGO_TARGET_DIR` on a drive with room. Push `agent/ai-live-mask`; merge into `dev` only
  after the user's OK.
- **No scanner.** The USB session on this laptop owns the scanner, the driver crates
  (`scancraft-driver-revopoint`, `scancraft-driver` USB parts) and the Connect stage; do not touch
  those files. It also edits `scancraft-pipeline` (host fixes for laser frames) and may touch
  `apps/scancraft/src/worker.rs`: keep your changes there small and rebase often.
- Test with the simulator (`scancraft --mock`, it has a calibrated RGB camera and a turntable desk
  scene with a vase, a canister and a block, plus exact truth: `crates/scancraft-driver/src/mock.rs`
  `scan_truth`), the AI test project (`apps/scancraft/examples/make_ai_test_project.rs`, 18 RGB
  keyframes) and, once the USB session has recorded them, its turntable recordings with colour (ask
  the user where they are; they stay outside the repo).
- Model files never go into git. The models are already published (step 2); publishing anything
  new (another release, an upload elsewhere) needs the user's OK first.
- Automatic choices need a user override (the user's standing rule): if the app picks a variant,
  switches a view or erodes a mask by itself, the user can see that it did and undo or change it.

## How the live mask works today

Per frame (`apps/scancraft/src/worker.rs:305-413`, `live_ai.rs`):

1. The worker takes the newest frame (older ones are dropped) and calls `LiveAiRunner::step`, which
   clones the full colour image (1280x1024 on the POP 4, ~3.9 MB) into a job and `try_send`s it to
   a one-slot channel (`live_ai.rs:443-468`, `513-577`). If the helper thread is busy the frame is
   not segmented.
2. The helper loads the engine lazily on its first job, even before any click (`live_ai.rs:449-455`),
   runs reset / add_prompt / propagate, resamples the answer to full colour resolution, runs
   `mask_anchor` (two passes over the mask) and builds the overlay image at full colour resolution
   (`live_ai.rs:306-380`).
3. `gate` (`live_ai.rs:602-644`) uses the newest reply, which belongs to an older colour frame.
   Masked → `mask_depth_map` keeps the depth pixels that project into the mask (per pixel on the
   CPU, `665-688`). Lost (IoU < 0.5) or Lagging (mask ≥ 12 host frames old, `:26-28`) → track only,
   nothing fused. No reply / error / no on-device depth / no colour camera → held.
4. **The mask is not warped to the current pose and not eroded** (`Mask2D::eroded` exists,
   `scancraft-segment/src/postprocess.rs:117`, unused here). A mask from colour frame t−k cuts
   depth frame t: that is the background leak at the object's edge when the scene moves.

Speed (Radeon 890M, video clips, not in the app; `merge-and-ai.md:216`, AGENTS.md sam-fast entry):
`512-mem2-fp16` 106-111 ms per frame, `1024-fp32` 1004-1034 ms, CPU 8 threads 326-430 / 2290 ms.

**What users get: the 1024 px model.** The download (`ai_pack.rs:79-86`, `550-607`) installs only the
1024 px graphs; the 512 px live variants come only through "From folder…" (`493-525`), and the
modal says so (`396-403`). Their SHA-256 pins are in `scancraft-segment/src/manifest.rs:36-70`; they
were published as a GitHub release on 2026-12-06 (step 2), but the app does not download them yet.
So the live mask runs at ~1 s per frame, segments one frame in 6-7 at
Full-field HD's ~6.5 fps, and its mask is ~1 s old, still under the 12-frame Lagging limit, so
those stale cuts are fused [inference].

Other gaps found in the code:
- **First use is slow and repeats on every app start:** the files of every installed variant are
  hashed three times (`ai_pack.rs:210-267`, `video.rs:144-224`, `graphs.rs:46-47`), every candidate
  gets a CPU reference build, a CPU + DirectML self-test and a 5-frame benchmark
  (`video.rs:49-131`, `392-407`); the chosen variant is not cached; nothing warms up at app start.
  Not timed anywhere.
- **Clicks:** the camera inset starts on IR/Depth and nothing switches it to Colour
  (`ui_viewport.rs:1113-1162`); gestures work only in the Colour view; it is 410 px wide by
  default. The Colour view shows the overlay of SAM's last processed frame, not the live image
  (`ui_viewport.rs:1147`), and a click is applied to the next frame sent to SAM, so on a moving
  scene with the 1024 model a click can land off the object [inference].
- **No timings anywhere in the app:** `FrameTimings` (`video.rs:260-354`) are not logged, shown or
  written to the capture record. Mask age and per-frame ms are not shown.
- **The mask is not recorded:** neither masks nor clicks are saved, so a replay of an AI-masked
  session sees unmasked depth (`replay.rs:395`, `481-484` only warn), and the post-scan tool cannot
  start from the live lock.
- **Host-depth modes hold every frame:** VCSEL, Hybrid and the laser modes give `NoDepth`
  (`live_ai.rs:602-626`). Applying the mask inside the pipeline would fix it, but
  `scancraft-pipeline` is the USB session's area right now: **out of scope; write down a design in
  your report.**
- **mem2 and prompts** [inference]: with 2 static memory blocks, conditioning frames come first and
  the list is cut to 2 (`memory_bank.rs:299-316`), so after a lock plus one exclusion no recent-frame
  memory is left. Check `max_cond_frame_num` in the 512 `constants.json`.
- Only a scripted fake ever drove the live path: real SAM 2.1, the GPU and the "negative point +
  anchor positive" correction mid-sequence were never run in the app. There are no `--auto` steps
  for the live mask (`dev.rs:455-482`).

## Order of work

### 1. Measure first (simulator, this machine's GPU)

- Add `--auto` steps for the live mask: enable, click at a view point (`liveclick:x,y`), exclude,
  box, reset; the report proposed `liveai`, `liveclick`, `liveexclude`, `livereset`.
- Log `FrameTimings` plus the app-side costs (colour clone, resample, `mask_anchor`, overlay build,
  `mask_depth_map`, texture upload) at debug level, and write a per-session summary into the
  capture record (`capture.json`): engine load time, chosen variant and provider, ms per SAM step,
  frames segmented / skipped, mask age (mean, max), frames held by reason.
- A measurement on the simulator with the real model, 1024 and 512 variants: first-load time with 1
  and with 4 variants installed, ms per frame, mask age, held fraction, and **background leak** =
  fused points that are not on the clicked object, judged against the simulator's truth geometry
  and poses. Turntable turning and still. This is the baseline every later step is judged against;
  put the numbers in the report before you change behaviour.

### 2. Get the fast model to users

**Where the models come from (the user's decision, 2026-12-06): GitHub first; Hugging Face only
where GitHub has no copy.** They are published as the GitHub pre-release `ai-models-sam21-v1`
(https://github.com/Pixelplanet/scancraft/releases/tag/ai-models-sam21-v1), one `.tar.gz` per
model folder, each with one top folder named like the folder the app expects under
`%LOCALAPPDATA%\ScanCraft\ai\models\` and with `LICENSE` + `NOTICE`; `SHA256SUMS` lists the archives.
Every file inside matches the pins in `manifest.rs` (checked when publishing, and the archives
unpack with Windows' own `tar.exe`, which the download already uses):

| Archive (`releases/download/ai-models-sam21-v1/…`) | Archive SHA-256 | Bytes |
| --- | --- | --- |
| `scancraft-ai-sam21-tiny-video-onnx.tar.gz` (1024 px, unchanged mirror of the pinned Hugging Face files) | `de6d75a78ded4413fd8d0d51ff1c74b31b8be53fc7458d76ce389c2a0169d2db` | 146 705 568 |
| `scancraft-ai-sam21-tiny-512-mem2-fp16.tar.gz` | `a44af851d4386ad1e66db64c10209583f09e571358eeae4e849f350d0a91aec3` | 84 666 585 |
| `scancraft-ai-sam21-tiny-512-mem2-fp32.tar.gz` | `0e7231e1ed2372b804889abb560d341bb4a512e6b1d2128a5e53676986bc21d4` | 156 855 648 |
| `scancraft-ai-sam21-tiny-512-mem4-fp16.tar.gz` | `5b19ed50b3623bee1b7b7d57f54bf25b5e6ebd01e15d52175700a42bec4aaf20` | 84 667 559 |
| `scancraft-ai-sam21-tiny-512-mem4-fp32.tar.gz` | `d1459e73e7d31986b2a2b15fb1b8bb7f49c772a31229d70bee75fd73bd4aae95` | 156 856 600 |

A published model set is never replaced; a change is a new release (`ai-models-sam21-v2`, …).

- Change the download (`ai_pack.rs:550-607`) to take the models from that release: check the
  archive's SHA-256 and size, unpack into a temporary folder, check every file against the pins in
  `manifest.rs`, then move the folder into place (never a half-unpacked model; same rules as
  `tools/testdata/fetch.sh`). For the 1024 px graphs fall back to the pinned Hugging Face files (the
  current code path) when GitHub cannot be reached; the 512 px graphs exist only on GitHub. ONNX
  Runtime and DirectML stay on their official NuGet packages. Put the release URLs and archive
  hashes next to the file pins in `manifest.rs`, one place to change.
- What is downloaded by default: the 1024 px model (post-scan tool) and `512-mem2-fp16` (live),
  plus `512-mem2-fp32` if measurement shows FP16 is slow or fails on some adapters (CPU path);
  `mem4` on request. Decide with numbers, and update the sizes the consent modal and the installer
  option name (`packaging/windows/scancraft.iss:87` and `:219-247` say "about 380 MB" today); the
  live "fallback" note goes away once a 512 px model is present.
- Cache the chosen variant and provider (keyed by the variant hashes, the GPU adapter and driver
  version, the app version) so a restart loads it directly; hash each file once (or trust a size +
  modified-time cache after the first full check); warm the engine up in the background when the
  mask is ticked or Live Preview starts, with the status saying so. The AI models modal shows the
  chosen variant and lets the user pick another one or run the benchmark again.

### 3. Make the live mask follow the scene

Judge each change against the step 1 baseline (leak, held fraction, mask age); keep what helps.

- **Warp the mask to the current frame** using the tracker's pose and the depth: register the frame
  first (track only), move the mask from the colour frame's pose to the current one, then cut and
  fuse. Alternative or complement: project the object-only fused model into the current colour
  frame as a geometric mask and let SAM confirm and refine it, which also lets SAM run only every
  Nth frame. Say which you chose and why, with numbers.
- Erode the mask with its age (pixels per frame of age, capped), and make the Lagging limit a time
  (ms) instead of 12 host frames.
- Overlay at the inset's size, not 1280x1024; no clone or upload when unchanged.
- Skip `memory_encoder` on frames that do not go into memory, if the memory bank allows it
  (`video.rs:307-323`).
- Measure IO binding / tensors kept on the GPU and the CPU transposes (`graphs.rs:199-284`,
  `runtime.rs:121-139`); do it only if it saves a measurable share of the frame.

### 4. Make the live mask easy to use

- Switch the inset to Colour when the mask is ticked (the user can switch back), and show the
  **live** colour image with the last mask drawn over it, warped as in step 3, so a click lands
  where the user sees the object. Map a click to the frame it was made on.
- Show mask age and ms per frame next to the IoU row; say what a hold means ("Waiting for the AI ·
  nothing captured").
- Record the mask: an optional `pass-<id>/live_mask.bin` per session (frame index, device index,
  RLE mask at SAM resolution, IoU, prompts with frame indices), saved with the pass, format version
  unchanged (optional file, like `markers.json`). `scancraft --replay-pass` then applies it through
  the same `gate`, so an AI-masked session replays as it ran (`set_lockstep` is `#[cfg(test)]`
  today, `live_ai.rs:255-264`).

### 5. Post-scan AI Segment tool (Clean stage)

Today (`app.rs:3471-3643`, `ai_segment.rs`): opening decodes every keyframe JPEG on the UI thread
(`ai_segment.rs:208-229`); every click resets SAM and runs the 1024 vision encoder again
(`305-320`, ~0.48 s on the 890M, several seconds for the first click with the self-test); clicks
and frame buttons are ignored while a job runs (`ui_ai.rs:201`, `272-278`); Propagate All runs
forward then backward over all keyframes at ~0.9-1 s each.

- Decode keyframes in the background; cache the vision encoder output per keyframe so a click only
  runs the decoder; queue clicks made while a job runs instead of dropping them.
- Start from the live mask when the pass has one (step 4): the object is already chosen.
- Offer the 512 variant for clicking and for a quick first propagation, 1024 for the final one,
  if the measured IoU difference on the test project allows it (512 vs 1024 mean IoU 0.939-0.972
  on the video clips).
- Progress and a Cancel for Propagate All.

## Done when

- Numbers before and after on this machine in `docs/reports/2026-12-xx-ai-live-mask.md`: first-load
  time (cold and cached), ms per frame, mask age, held fraction and background leak on the
  simulator, post-scan time per click and for Propagate All on the test project. Real colour from
  the USB session's turntable recordings if they exist by then.
- The live mask runs end to end with the real model in the app (`--auto` script + screenshots), and
  an AI-masked session replays as it ran.
- The 512 download is ready to switch on, waiting only for the user's hosting decision (or switched
  on after it).
- Tests for every behaviour change (the fake backend for logic, `#[ignore]` real-model tests that
  you ran), workspace tests pass on Windows, `docs/open-issues.md` §3.4 / §4.6 and
  `merge-and-ai.md` updated, AGENTS.md session log line.
