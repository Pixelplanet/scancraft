# Attribution

ScanCraft's desktop interface is built in the look of **SolidCraft**
(<https://github.com/bherbruck/solidcraft>, © SolidCraft contributors, MIT OR Apache-2.0 — the
same licence as ScanCraft). Code and assets were ported from the checkout in
`scratch/solidcraft`; ported files say so in their header comments.

## Ported code

| ScanCraft | SolidCraft source |
| --- | --- |
| `crates/scancraft-ui/src/theme.rs` | `assets/styles/ui/palettes.rs` (`Tokens::light` dimensions, `Tokens::dark` colours); `crates/ui-egui/src/theme.rs` (`visuals`, `apply`, `shell_shadow`) |
| `crates/scancraft-ui/src/fonts.rs` | `crates/ui-egui/src/fonts.rs` (`base_font_definitions`, weight helpers) |
| `crates/scancraft-ui/src/icons.rs` | `crates/ui-egui/src/icon_svg.rs` (palette-role resolution), `assets/icons/ui/design/palette.toml` (dark role values) |
| `crates/scancraft-ui/src/kit/chrome.rs` | `ui_kit/container.rs` (`Container::frame`), `ui_kit/panel.rs` (`panel_header_hover`, `header_actions`), `ui_kit/disclosure.rs`, `ui_kit/actions.rs`, `browser.rs` (`browser_header`), `status_bar.rs`, `shell.rs` (`SHELL_GAP`) |
| `crates/scancraft-ui/src/kit/tree.rs` | `ui_kit/tree.rs` (`tree_row`), `ui_kit/history.rs` (`TREE_ROW_HEIGHT`) |
| `crates/scancraft-ui/src/kit/form.rs` | `ui_kit/layout.rs` (`scope`, `sized_row_body`, `section_heading`, `section_with_badge`), `ui_kit/choice.rs` (`segmented`), `ui_kit/checks.rs`, `ui_kit/fields.rs` (`slider`, `dropdown`), `ui_kit/actions.rs` (`button_widget`) |
| `crates/scancraft-ui/src/kit/ribbon.rs` | `toolbar.rs` (ribbon constants, `ribbon_tabs`, `ribbon_tab_style`, button and section painting, `ribbon_button_width`, `ribbon_label_lines`), `shell.rs` (`Cards::new`) |
| `crates/scancraft-ui/src/kit/nav.rs` | `ui_kit/navigation.rs` (`NAV_*` metrics, `navigation_button`, `navigation_fill`, `navigation_ink`, `navigation_separator`, `navigation_surface`), `navigation_bar_view.rs` (`measure_row`) |

## Gaussian splatting (not in this release)

`scancraft-splat` (Brush, Burn and CubeCL) is not linked into `scancraft.exe` or any tool in this release. The dependency details below apply only when building that separate crate; its MPL-2.0 dependencies do not occur in the shipped executables.


| Dependency | Licence | Use |
| --- | --- | --- |
| **Brush** — `brush-train`, `brush-render`, `brush-dataset`, `brush-serde`, `brush-vfs` (tests) and their internal crates (<https://github.com/ArthurBrussee/brush>, © Arthur Brussee and contributors) | Apache-2.0 | Gaussian-splat training, rendering and 3DGS PLY export, used as a library at a pinned git revision. No Brush code is copied into this repository. |
| **Burn** (<https://github.com/tracel-ai/burn>) and **CubeCL** / **CubeK** (<https://github.com/tracel-ai/cubecl>), pulled in by Brush | MIT OR Apache-2.0 | Tensor/autodiff framework and wgpu compute backend Brush runs on. |
| `kiddo` | MIT OR Apache-2.0 | k-d tree for the initial splat scales (already used by `scancraft-slam`). |

For a build that includes `scancraft-splat`, Brush's licence requires keeping its copyright/licence notice with redistributed binaries: ship `LICENSE` from the Brush repository (Apache-2.0). Licences of everything compiled into that separate crate at the pinned revision (`cargo tree -p scancraft-splat -e normal,build --format "{l}|{p}"`): MIT and/or
Apache-2.0 for almost all crates, plus Unicode-3.0, Zlib, BSD-2/3-Clause, ISC, BSL-1.0,
Unlicense, Apache-2.0 WITH LLVM-exception — and two crates under **MPL-2.0** (`buildid`,
`colored`, used by Burn/CubeCL). MPL-2.0 is file-level weak copyleft: it only requires that the
source of those (unmodified, crates.io) files stays available, which it does; it places no
obligation on ScanCraft's own code. No GPL/LGPL/AGPL dependency. Brush itself enforces a
permissive allow-list with `cargo deny`.

The shipped app links no copyleft code. `self_cell` is used under Apache-2.0 (its dual licence is Apache-2.0 OR GPL-2.0-only); release licence checks record this explicit choice.

## Optional AI segmentation downloads (after consent)

These components are not included in the ScanCraft release package. The app downloads and installs them only after the user consents:

| Component | Licence / notice |
| --- | --- |
| `ort` and `ort-sys` Rust crates | MIT OR Apache-2.0; dynamically load ONNX Runtime, whose implementation is not linked into ScanCraft. |
| ONNX Runtime 1.24.4 | MIT, Microsoft. Downloaded from NuGet; its licence and third-party notices are kept beside its DLLs. |
| DirectML 1.15.4 | Microsoft DirectML licence and diagnostics notice. Downloaded from NuGet; ScanCraft does not redistribute it. |
| SAM 2.1 Tiny weights and ScanCraft's 512 px derived exports | Apache-2.0, Meta. Exports are distributed in the `ai-models-sam21-v1` release asset with its LICENSE and NOTICE. |

## Libraries used for project bundles (`crates/scancraft-io`)

| Dependency | Licence | Use |
| --- | --- | --- |
| `zip` 0.6 (<https://github.com/zip-rs/zip>) | MIT | Reading and writing `.scancraftz` bundles (plain ZIP64, stored entries, raw copy of unchanged entries). ScanCraft enables only its `deflate` feature (no encryption). |
| `crc32fast` | MIT OR Apache-2.0 | ZIP CRC-32 of every bundle entry. |
| `sha2` (RustCrypto) | MIT OR Apache-2.0 | SHA-256 per entry in a bundle's manifest. |
| `flate2` with `miniz_oxide` | MIT OR Apache-2.0 | Reading entries that another ZIP program re-packed with deflate. |
| `windows-sys` (Windows), `libc` (elsewhere) | MIT OR Apache-2.0 | Lock files (is the owning process still running?) and the free-space check. |

## Code derived from other projects

Used under the MIT licence; its text (identical to `LICENSE-MIT` apart from its title line and copyright line)
applies to these portions with the upstream copyright line given below.

| ScanCraft | Source | Licence | What was taken |
| --- | --- | --- | --- |
| `crates/scancraft-driver-revopoint/src/quicklz.rs` | `quicklz` crate 0.3.1 (<https://github.com/ReSpeak/quicklz>, tag `v0.3.1`, commit `d905415a88aed6dae685bae500025ccc81de3822`; its LICENSE-MIT: "Copyright (c) 2015 Sebastian Neubauer") | MIT OR Apache-2.0, used under MIT | The level-1 part of its `decompress` (control word, `next_hashed`, `update_hashtable`, `copy_buffer_bytes`, the plain tail) and its format description `Format.md` (same commit), rewritten for slices, a prefix-only decode, stored blocks with any level bits and runs of literals. The crate itself is only a dev-dependency (reference coder for the tests); it is not linked into ScanCraft. |

## Assets

- `crates/scancraft-ui/assets/icons/` — SolidCraft UI icon masters from
  `assets/icons/ui/design/svg/{model,flat,workspace}` (MIT OR Apache-2.0). `model/pause.svg` and
  `model/stop_capture.svg` were drawn for ScanCraft after SolidCraft's `play.svg`, using the same
  palette roles.
- `crates/scancraft-ui/assets/fonts/` — IBM Plex Sans (variable) and IBM Plex Mono, SIL Open Font Licence 1.1 (`OFL-IBMPlexSans.txt`, `OFL-IBMPlexMono.txt`), as bundled by SolidCraft. The app also embeds egui default fallback fonts: Hack (MIT, with Bitstream Vera / DejaVu parts; `Hack-Regular.txt`), Noto Emoji (OFL-1.1), Ubuntu Light (Ubuntu Font Licence 1.0) and emoji-icon-font (MIT). Their licence files ship under `licenses/` in release packages.

## Release notices

The generated `THIRD-PARTY-LICENSES.html` lists the dependency licence texts for the shipped app and command-line tools. The `licenses/` folder contains the embedded font licences.
