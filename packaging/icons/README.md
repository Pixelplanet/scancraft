# ScanCraft Icons

Application, shortcut, installer, document (MIME), and Linux desktop icons for ScanCraft, built around the **Laser-Scanned Cube** mark (solid steel-blue lower half, cyan laser scan plane, structured wireframe + point-cloud upper half on ScanCraft's `#1C1F26` dark squircle).

Every SVG, PNG, and multi-resolution `.ico` is generated deterministically from one script (requires Python 3.10+ with Pillow):

```bash
python packaging/icons/make_icon.py
```

## File inventory & integration points

### Core app icons (already wired)

| File | Format / Sizes | Used by |
| --- | --- | --- |
| `scancraft.png` | `256×256` RGBA PNG | Embedded via `include_bytes!` in `apps/scancraft/src/main.rs` for the runtime window & taskbar icon (`egui::ViewportBuilder::with_icon`). |
| `scancraft.ico` | `16, 24, 32, 48, 64, 128, 256` px ICO (optical simplified art at `≤32 px`) | Embedded into `scancraft.exe` by `apps/scancraft/build.rs` (`winresource`) for Explorer, Taskbar, Start menu, and *Settings → Apps*. |

### Windows installer, shortcut & file-type icons (ready for `packaging/windows/scancraft.iss`)

| File | Intended use in `packaging/windows/scancraft.iss` |
| --- | --- |
| `scancraft-setup.ico` | `SetupIconFile` for `ScanCraft-Setup-<version>.exe` (teal download-arrow badge). |
| `scancraft-record.ico` | `IconFilename` for `ScanCraft (record raw streams)` Start menu shortcut (red REC badge). |
| `scancraft-mock.ico` | `IconFilename` for `ScanCraft (simulated scanner)` Start menu shortcut (amber sim badge). |
| `scancraft-project.ico` | `DefaultIcon` for `.scancraft` (`ScanCraft.Project` registry ProgID). |
| `scancraft-bundle.ico` | `DefaultIcon` for `.scancraftz` (`ScanCraft.Bundle` registry ProgID). |

### Master SVGs (`svg/`)

| File | Purpose |
| --- | --- |
| `svg/scancraft.svg` | Full-detail `512×512` app icon master. |
| `svg/scancraft-small.svg` | Optical-size simplified `512×512` master tuned for `16–32 px`. |
| `svg/scancraft-mark.svg` | Bare Laser-Scanned Cube on transparent background (for the in-app `app_bar` brand mark, About dialog, or README). |
| `svg/scancraft-symbolic.svg` | Monochrome `#2e3436` (GNOME symbolic grey) `16×16` icon for GNOME/KDE top bars and light/dark themes. |
| `svg/scancraft-setup.svg` | Vector master for `scancraft-setup.ico`. |
| `svg/scancraft-record.svg` | Vector master for `scancraft-record.ico`. |
| `svg/scancraft-mock.svg` | Vector master for `scancraft-mock.ico`. |
| `svg/scancraft-project.svg` | Vector master for `.scancraft` project files. |
| `svg/scancraft-bundle.svg` | Vector master for `.scancraftz` project bundles. |

### Linux Freedesktop package assets (`linux/`)

Install into `/usr/share` (or `~/.local/share` for per-user installs, or AppImage/Flatpak staging):

- `linux/hicolor/scalable/apps/scancraft.svg` → `icons/hicolor/scalable/apps/scancraft.svg`
- `linux/hicolor/symbolic/apps/scancraft-symbolic.svg` → `icons/hicolor/symbolic/apps/scancraft-symbolic.svg`
- `linux/hicolor/<N>x<N>/apps/scancraft.png` (`16` to `512` px) → `icons/hicolor/<N>x<N>/apps/scancraft.png`
- `linux/hicolor/scalable/mimetypes/application-x-scancraft-project.svg` → `icons/hicolor/scalable/mimetypes/`
- `linux/hicolor/scalable/mimetypes/application-x-scancraft-bundle.svg` → `icons/hicolor/scalable/mimetypes/`
- `linux/scancraft.desktop` → `applications/scancraft.desktop`
- `linux/scancraft-mime.xml` → `mime/packages/scancraft.xml` (followed by `update-mime-database` and `gtk-update-icon-cache`)
