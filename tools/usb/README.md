# USB test helpers (POP 4 over USB, Windows)

Used for phase 1 of `docs/architecture/usb-transport.md`; results in
`docs/protocol/captures/2026-12-01-usb-streams.md`. All need `usb_probe`
(`cargo build -p scancraft-driver-revopoint --example usb_probe`) and write only to the folder you
pass (keep it outside the repository; frames contain no serial, calibration files do).

| Script | What it does |
| --- | --- |
| `full_field.sh OUT ZMIN ZMAX [FRAMES]` | Full-field HD over USB in Revo's start order (display type 4, format 3, UVC type 17, trigger mode, the General preset's DSP messages one per frame, `0xb04 0` at the end). Needs `USB_PROBE=<path to usb_probe.exe>`. Git Bash: it sets `MSYS_NO_PATHCONV=1` itself. |
| `plane_rms.py CAMPARAM DIR [FIRST]` | Plane RMS per frame, the method of `examples/hybrid_eval.rs` (RANSAC plane, 1 mm band, PCA RMS; local RMS = median over 16×16 px cells). Needs a flat target. |
| `cylinder_fit.py CAMPARAM DIR U0 U1 [FIRST]` | Cylinder fit (radius, axis tilt, RMS) to the depth pixels in columns U0..U1, e.g. a can standing upright. |

`CAMPARAM` is `camparam.yaml` as read by `usb_probe info` (it saves it as `camparam_camparam.yaml`).
Python 3 with numpy (and scipy for the cylinder fit).
