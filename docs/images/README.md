# README screenshots

Four PNGs used by the top-level `README.md`. They show only the simulator
(`--mock --mock-modes pop4`) and the published test set `revo-shell-v1`; no scanner, no personal
data (projects live in `/tmp/ScanCraftDemo`, the home folder is a scratch one). Each is under
400 KB (`pngquant --quality=90-100`). Made on 2026-12-12 with the layout of round 2 (version 0.3.0).

| File | Size | Shows |
| --- | --- | --- |
| `scan-capturing.png` | 1600x1000 | Scan stage while capturing the simulator's turntable scene (Full-field HD + Feature): the Camera View (IR) at the left, the model grown to about 208 000 points in the 3D view, ribbon in the Recording state. |
| `scan-setup.png` | 1440x900 | The Scan Setup dialog with the simulator connected: Full-field HD, Feature tracking, Everyday object (the defaults, chosen explicitly). |
| `align.png` | 1440x900 | Align stage: S1, S2, S3 of `revo-shell-v1` imported, Align All accepted ("Aligned 3 of 3"), Pass Colours on, framed from the side so the outside scan (blue) and the inside scans (orange) are seen together. |
| `mesh-solid.png` | 1440x900 | Mesh stage: Make Solid with default settings on the same three aligned scans (2.6 M triangles, watertight, wall 3.0 mm), seen from inside the shell. |

## How to refresh them

Needs Linux with `Xvfb`, Mesa software rendering (`libgl1-mesa-dri`), `libxcursor1`, `libxrandr2`,
`libxi6`, `libxkbcommon-x11-0`, `pngquant`. Build once: `cargo build --release -p scancraft`.

```bash
Xvfb :99 -screen 0 1700x1100x24 &
export DISPLAY=:99 WINIT_UNIX_BACKEND=x11 LIBGL_ALWAYS_SOFTWARE=1
unset WAYLAND_DISPLAY
export HOME=/tmp/demohome          # scratch home: settings, logs, no user name anywhere
mkdir -p $HOME /tmp/ScanCraftDemo /tmp/shots
tools/testdata/fetch.sh --dest /tmp/testdata revo-shell-v1
D=/tmp/testdata/revo-shell-v1
S=target/release/scancraft          # or $CARGO_TARGET_DIR/release/scancraft
```

`wait:N` counts frames, not seconds; software rendering makes frames slow with 1.6 M points, so
the Align / Mesh runs take minutes. The process can hang in `quit` after a capture: kill it once
the `shot:` file exists.

**scan-capturing.png** (1600x1000; the model changes little after ~700 frames, take the shot
anywhere between 700 and 1200 frames, the one used was at 1200):

```bash
$S --mock --mock-modes pop4 --auto "size:1600,1000,wait:40,stage:scan,start,wait:1200,shot:/tmp/shots/scan-capturing.png,quit"
```

**scan-setup.png**:

```bash
$S --mock --mock-modes pop4 --auto "size:1440,900,wait:40,stage:scan,scansetup,wait:40,shot:/tmp/shots/scan-setup.png,quit"
```

(Full-field HD / Feature / Everyday object are the dialog's defaults, so no tile step is needed.
To pick tiles explicitly use `setuptile:light:fullfieldhd`, `setuptile:tracking:feature`,
`setuptile:object:general` (the enum names of `scancraft_driver::modes`, case ignored; "Everyday
object" is `General`).)

**The project for align.png and mesh-solid.png** (about 3 min for Align All; saved so the next
two runs start from it):

```bash
$S --mock --mock-modes pop4 --auto "size:1440,900,wait:40,stoppreview,rename:Revo shell part,\
import:$D/S1/raw_preview.ply,wait:100,import:$D/S2/raw_preview.ply,wait:100,import:$D/S3/raw_preview.ply,wait:100,\
stage:align,wait:40,alignall,wait:100,accept,wait:100,save:/tmp/ScanCraftDemo/shell,wait:100,quit"
```

(The tab then reads "shell": saving to a folder renames the project after the folder.)

**align.png**: open the project, frame, orbit once, frame again:

```bash
$S --mock --mock-modes pop4 --auto "size:1440,900,wait:40,stoppreview,open:/tmp/ScanCraftDemo/shell,wait:150,\
stage:align,wait:30,fit,wait:30,drag:870,600,-200,80,wait:40,fit,wait:40,shot:/tmp/shots/align.png,quit"
```

**mesh-solid.png**: same project, Make Solid with its defaults (about 2 min), the same orbit:

```bash
$S --mock --mock-modes pop4 --auto "size:1440,900,wait:40,stoppreview,open:/tmp/ScanCraftDemo/shell,wait:150,\
stage:mesh,wait:30,tool:makesolid,wait:30,apply,wait:100,fit,wait:60,drag:870,600,-200,80,wait:40,fit,wait:40,shot:/tmp/shots/mesh-solid.png,quit"
```

Finish each image with `pngquant --quality=90-100 --speed 1 --force --output docs/images/<name>.png /tmp/shots/<name>.png`
and look at it for paths, user or machine names before committing. `stoppreview` removes the
"Live preview" pill from the Align and Mesh shots. The drag values pick the angle; a drag of
`0,-160` instead gives a view from the rim, `300,60` the outside of the shell.
