# ScanCraft icon

**Replace these two files to change the icon:**

- `scancraft.png` — 256 x 256, transparent background. The window and taskbar icon
  (`apps/scancraft/src/main.rs`, built into the exe with `include_bytes!`).
- `scancraft.ico` — the same picture at 16, 24, 32, 48, 64, 128 and 256 px. Embedded in
  `scancraft.exe` as its Windows icon (Explorer, shortcuts, Start menu; `apps/scancraft/build.rs`)
  and used by the installer (`packaging/windows/scancraft.iss`: setup and Settings > Apps).

Make the `.ico` from a new PNG (needs Python with Pillow):

    python packaging/icons/make_icon.py

`--placeholder` first redraws the current placeholder (the app's blue cube) into `scancraft.png`.
Rebuild the app afterwards (`cargo build` picks up both files).
