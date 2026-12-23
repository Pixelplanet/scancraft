# Shared test data

Real scans that tests and tools need on every machine, including the Linux sandboxes of the agent
pool. They are **GitHub release assets, not files in git**: [`sets.txt`](sets.txt) lists each set
with its SHA-256, size and download URL, and [`tools/testdata/fetch.sh`](../tools/testdata/fetch.sh)
downloads, checks and unpacks them. Never commit the data (PLY, `.mkf`, archives) to the
repository.

## Sets

### `revo-shell-v1`

Three Revo Scan 6 scans (Revopoint POP 4) of one thin plastic shell part, about
400 × 310 × 140 mm with a wall of about 3 mm. Its top is smooth: every bump on it in a mesh is a
marker sticker site or a cross-line laser artefact. Release `testdata-revo-shell-v1`
(pre-release), asset `scancraft-testdata-revo-shell-v1.tar.gz`, 46.5 MB.

| Folder | What | Files |
| --- | --- | --- |
| `S1` | outside of the part, no table | `raw_preview.ply` (292 742 points), `fused_0.34mm.ply` (Revo's Fused export, 622 043), `marker_framework.mkf` (69 markers) |
| `S2` | inside, on a table with marker blocks; shares no surface with S1 | `raw_preview.ply` (683 528), `fused_0.41mm.ply` (262 034), `marker_framework.mkf` (67) |
| `S3` | inside, on a table with marker blocks | `raw_preview.ply` (642 638), `marker_framework.mkf` (72) |
| `truth` | older reference transforms, not ground truth (see below) | `results.csv`, `composed_S2_S1.txt`, `composed_S1_S2.txt` |

Also in the set: `README.md` and `list.txt`, the `key = path` list for `SCANCRAFT_ALIGN_DATA`
(paths relative to it). PLY files are binary little-endian with float `x y z nx ny nz` in mm,
each scan in its own frame; a fused cloud is in the frame of its scan's `raw_preview.ply`.
`marker_framework.mkf` is Revo's marker list in that frame
([format](../docs/protocol/revo-marker-framework.md)). The tests and notes call the scans S1, S2,
S3 (`docs/architecture/merge-and-ai.md` §3, `docs/open-issues.md` §2.3–2.8).

**`truth/` is not ground truth.** There is none for these scans; Revo's markers (`.mkf`) are the
better reference. `truth/` holds the older transforms that `merge_ply --truth` and the fallback of
`real_data.rs` (scans without markers) use: the `S3->S1` row of `results.csv` and
`composed_S2_S1.txt` (S2 chained through S3). They are about 1.1° / 2–2.5 mm off the marker fit.
`composed_S1_S2.txt` is the chain the other way round; it is not the exact inverse (about 3° and
19 mm apart), and no code reads it. The other rows of `results.csv` are raw pairwise `align_ply`
results; `S1->S2` and `S2->S1` have the verdict Poor and are wrong placements (the two scans
share no surface). The set's own `README.md` still calls the folder "verified"; a published set
is never changed, so this page carries the correction.

### `usb-pop4-v1`

Three capture passes ScanCraft recorded from a Revopoint POP 4 over **USB** on 2026-12-07
(firmware v5.3.99, shell commands as HID reports): Cross Lines + Marker, Single Line + Marker and
VCSEL Rapid + Feature, the scanner still in front of a marker turntable turning at ~1.7 deg/s.
Release `testdata-usb-pop4-v1` (pre-release), asset `scancraft-testdata-usb-pop4-v1.tar.gz`,
350.8 MB.

| Folder | Mode | Live frames processed | Covers |
| --- | --- | --- | --- |
| `cross-marker/pass-2` | Cross Lines + Marker | 120 | USB YUY2 raw-pair decoding, cross-line geometry, marker tracking of a moving scene |
| `single-marker/pass-2` | Single Line + Marker | 117 | the same for the single line |
| `vcsel-feature/pass-2` | VCSEL Rapid + Feature | 20 | USB VCSEL slot pairs, host stereo |

Each folder is a pass folder as the app saves it, without the project file: `raw.bin` (infrared
images only), `capture.json`, `tracking.csv` (the live poses), `calibration/` (serial blanked; the
laser passes also hold the planes they started with) and the set's own `README.md`. The VCSEL
pass's colour stream is left out (it shows the room); Feature tracking does not read it. Notes on
the recordings: `docs/protocol/captures/2026-12-07-usb-hid-commands.md` §7-8.

### `revo-scraper-v1`

Three Revo Scan 6 scans (Revopoint POP 4, firmware v5.3.99, 2026-12-08) of a plastic ice scraper
lying on a marker turntable with marker blocks around it. They are real-world cases for object
isolation (a small, flat part on a busy table) and for alignment. ScanCraft's Align flipped one of
the three scans by 180° after cleaning ([open-issues](../docs/open-issues.md) §2.10). Release
`testdata-revo-scraper-v1` (pre-release), asset `scancraft-testdata-revo-scraper-v1.tar.gz`,
33.2 MB.

| Folder | What | Files |
| --- | --- | --- |
| `R1` | first scan, uncropped: part, turntable, table and marker blocks | `raw_preview.ply` (295 421 points), `marker_framework.mkf` (58 markers), `preview.png` |
| `R2` | second scan; Revo's preview was cropped to the part | `raw_preview.ply` (23 418), `fused_0.30mm.ply` (Revo's Fused export, 821 815), `marker_framework.mkf` (63), `preview.png` |
| `R3` | third scan: part, turntable and some of the table | `raw_preview.ply` (381 536), `fused_0.33mm.ply` (109 827), `marker_framework.mkf` (58), `preview.png` |

The formats are as in `revo-shell-v1`: each scan is in its own frame, a fused cloud is in its
scan's frame, and the `.mkf` is Revo's marker list in that frame. `preview.png` is Revo's
thumbnail. `list.txt` (keys `R1`-`R3`, `R2_fused`, `R3_fused`) is ready for `SCANCRAFT_ALIGN_DATA`
(`real_data_flip.rs`) and for `SCANCRAFT_SCRAPER_DATA` (`real_data_scraper.rs`). Left out of the
set: Revo's frame cache, its project file and the `param/` folder (they hold the device serial),
and Revo's meshes.

**The markers are no reference for the part**, although the set's own README says so. Every sticker
is on the turntable, the table or a block, and the scraper was laid down differently for each scan
(front up, back up, standing on its long edge). The marker transform puts the part 91° (R1 to R3) and
92° (R2 to R3) off. The reference is the part itself: R3 shares a whole face with each of the other
two. `real_data_flip.rs` holds it as fixed numbers (`R1_TO_R3`, `R2_TO_R3`, from an independent fit,
good to about 0.05° / 0.05 mm); `real_data_scraper.rs` fits it (`the_reference_poses_hold`). R1 and
R2 have little more than their edges in common, so a fit of these two alone can end about 1° off.
`R2_fused` is **not** cropped to the part (it has the table), `R3_fused` is.

Used by `real_data_flip.rs` (Flip and Align Pass on the three scans) and `real_data_scraper.rs`
(Align Pass and Align All after five cleanings, each result against the reference poses). All these
tests are ignored by default; those of `real_data_scraper.rs` skip with a message while the variable
is not set and fail when it is set and a file is missing:

```bash
export SCANCRAFT_SCRAPER_DATA=<dest>/revo-scraper-v1/list.txt   # fetch.sh prints this line
cargo test --release -p scancraft-align --test real_data_scraper -- --ignored --nocapture --test-threads=1
```

## Fetching

```bash
tools/testdata/fetch.sh                      # every set, into $SCANCRAFT_TESTDATA or ~/scancraft-testdata
tools/testdata/fetch.sh --dest /data/td revo-shell-v1
tools/testdata/fetch.sh --list               # the sets, their size and whether they are fetched
```

Runs in bash 3.2 or later: Linux, macOS and Git Bash on Windows (from PowerShell run it through
Git Bash, e.g. `& "C:\Program Files\Git\bin\bash.exe" tools/testdata/fetch.sh`). Needs curl or
wget, sha256sum or shasum, and tar. Each set lands in `<dest>/<set>`. A set already fetched with
the manifest's SHA-256 (the file `.fetched-sha256` in its folder) is skipped, so the script can
run at the start of every job. A download that does not match the manifest is deleted and the
script fails; an interrupted run leaves at most hidden `.<set>.*` leftovers, which the next run
removes, never a folder that looks complete. Runs into the same destination take turns (lock
folder `.<set>.lock`): a second run waits for the first (up to 10 minutes) and skips the set if
the first one fetched it. Only a
run killed outright (`kill -9`, power loss) leaves the lock behind; the waiting run names it, and
it can be deleted when no fetch is running. It ends with the set folders and, for
`revo-shell-v1` and `usb-pop4-v1`, the line to use (in Git Bash the path is printed in the
`E:/...` form Windows programs read):

```text
revo-shell-v1: /home/me/scancraft-testdata/revo-shell-v1
SCANCRAFT_ALIGN_DATA=/home/me/scancraft-testdata/revo-shell-v1/list.txt
usb-pop4-v1: /home/me/scancraft-testdata/usb-pop4-v1
SCANCRAFT_USB_DATA=/home/me/scancraft-testdata/usb-pop4-v1
```

Without the script: download the asset from the URL in `sets.txt`, compare `sha256sum` with the
manifest and unpack it anywhere (`tar -xzf`; in Git Bash give the archive as a relative path or
add `--force-local`, since GNU tar reads `E:/...` as a remote host).

## What uses `revo-shell-v1`

Set the variable first (bash; in PowerShell `$env:SCANCRAFT_ALIGN_DATA = "E:/.../list.txt"`):

```bash
export SCANCRAFT_ALIGN_DATA=$HOME/scancraft-testdata/revo-shell-v1/list.txt
D=$(dirname "$SCANCRAFT_ALIGN_DATA")         # the set folder, for the tools below
OUT=${SCANCRAFT_EVAL:-$HOME/scancraft-eval}  # where the tools below write, outside the repository
mkdir -p "$OUT"
```

On Windows set `SCANCRAFT_EVAL` first, to a folder on a drive with room rather than `C:` (on the
development PC `E:/Claude/eval`; AGENTS.md: test output stays out of the repository and off small
system drives).

A whole evaluation pass of a commit — the synthetic scenes, Plane Cut, isolation, and with
`--real` the Make Solid test below — with a `summary.json` to compare runs with, is
[`tools/eval/run.sh`](../tools/eval/run.sh) (`tools/eval/README.md`). Its `--real` fetches this
set itself into `$SCANCRAFT_TESTDATA` (default `$HOME/scancraft-testdata`).

Use release builds; the tests are ignored by default and skip themselves when the variable is
not set. Times are from the development PC.

**Alignment regression** (`crates/scancraft-align/tests/real_data.rs`, four tests: Align All of
S1–S3 with each scan as the reference, the fused clouds, whole scene; judged against Revo's marker
fit and the wall; about a minute per test, 256 s for all four):

```bash
cargo test -p scancraft-align --release --test real_data -- --ignored --nocapture --test-threads=1
```

**Trimmed-rim reverse ICP** (`crates/scancraft-align/tests/real_data_trim.rs`, one test: S1's rim
trimmed by Plane Cut at the grid + Isolate Object, then Align All in the order S2, S3, S1; the
S3 <-> S1 edge must be `Consistency::ReverseIcp` and S1 placed within 1.5 deg / 3 mm of the
built-in transform; about 75 s). It reproduces case 3c of
`docs/reports/2026-12-01-align-investigation.md`; `tools/eval/run.sh --real-align` runs it
together with the four `real_data` tests):

```bash
cargo test -p scancraft-align --release --test real_data_trim -- --ignored --nocapture
```

**Make Solid end to end through the app** (`make_solid_of_the_revo_scans_end_to_end` in
`apps/scancraft/src/app.rs`: Import Scan with Revo's markers, Align All, Make Solid, Save, Open;
writes `solid.ply`, the reports and `project/` to `SCANCRAFT_SOLID_OUT`; 99 s, one component,
genus 10 on 2026-11-30):

```bash
SCANCRAFT_SOLID_OUT=$OUT/solid-e2e cargo test -p scancraft --release make_solid_of_the_revo_scans -- --ignored --nocapture
```

**Import of real files** (`crates/scancraft-io/tests/real_scans.rs`: every PLY under a folder,
with stored and with estimated normals):

```bash
SCANCRAFT_IMPORT_DATA=$D cargo test -p scancraft-io --release --test real_scans -- --ignored --nocapture
```

**Example tools** that take scan paths (outputs go to `$OUT`, outside the repository):

```bash
# Align All + merge as the app does, compared with the older transforms in truth/ (order S1 S2 S3; ~1 min)
cargo run --release -p scancraft-align --example merge_ply -- $OUT/merge \
  $D/S1/raw_preview.ply $D/S2/raw_preview.ply $D/S3/raw_preview.ply --truth $D/truth
# Watertight solid of merge_ply's result (~30 s); SCAN_COLOURS maps merge_ply's scan colours to
# scans 1-3 (solid_ply's default colours are not merge_ply's)
SCAN_COLOURS="200,200,200=1;70,130,230=2;240,140,40=3" \
  cargo run --release -p scancraft-mesh --example solid_ply -- $OUT/merge/merged_by_scan.ply $OUT/solid
# Auto Orient and rim report on any cloud (e.g. the merged model)
cargo run --release -p scancraft-align --example orient_ply -- $OUT/merge/merged.ply
# Pairwise global alignment with views per pair (--prep part drops the table and marker blocks);
# S1<->S2 comes out Poor: they share no surface
cargo run --release -p scancraft-align --example align_ply -- $OUT/align \
  $D/S1/raw_preview.ply $D/S2/raw_preview.ply $D/S3/raw_preview.ply --prep part
# Object isolation (segment_object) on the inside scans
cargo run --release -p scancraft-fusion --example segment_ply -- $OUT/segment $D/S2/raw_preview.ply $D/S3/raw_preview.ply
# Import isolation vs. Plane Cut on a scan with a table
cargo run --release -p scancraft-synth --example synth_plane_cut -- --real $D/S3/raw_preview.ply
# Scanner realism numbers (density, normals, noise, marker rings); uses the .mkf beside the PLY
cargo run --release -p scancraft-synth --example synth_realism -- $D/S1/raw_preview.ply --rings
# Make Solid's laser-stray test on one scan (S3 has the laser lattice), flagged points as CSV
cargo run --release -p scancraft-mesh --example stray_dump -- $D/S3/raw_preview.ply $OUT/s3_strays.csv
```

In the app, Import Scan on the three `raw_preview.ply` files brings Revo's markers along from
the `marker_framework.mkf` beside each file. `mesh_project` reads only the old `project.json`
project folders, so it does not open the `project/` the Make Solid test writes.

## What uses `usb-pop4-v1`

**Replay regression** (`usb_recordings_replay_to_the_live_poses` in `apps/scancraft/src/replay.rs`:
each pass replayed headless must give the live run's frames, states and poses, within 0.1 mm /
0.05 deg; on Windows the marker passes come out within 0.0001 mm, VCSEL within 0.01 mm; ~10 s):

```bash
export SCANCRAFT_USB_DATA=$HOME/scancraft-testdata/usb-pop4-v1
cargo test -p scancraft --release usb_recordings_replay -- --ignored --nocapture
```

One pass by hand: `scancraft --replay-pass $SCANCRAFT_USB_DATA/cross-marker 2 --out $OUT/replay`
(prints the comparison with the live run, writes the replayed poses and points).

## Rules for sets

- **A published set is never replaced.** Not the asset, not the files in it. A change (more scans,
  a fixed file) is a new set with a new name (`revo-shell-v2`) and a new release; tests move to it
  in a commit, so an old commit still fetches the data it was tested with.
- Only data the owner agreed to publish: no personal data, no serial numbers, no raw scanner
  recordings with network details.
- The download URLs live only in `sets.txt`. If the data move to another repository, change the
  URLs there.

## Publishing a new set

1. Put the files in one folder named like the set, with a `README.md` (what each file is, units,
   frames) and, if tests read it through a list, a `list.txt` with paths relative to it.
2. Pack it with that folder as the only top entry, and note SHA-256 and size:

   ```bash
   tar -czf scancraft-testdata-<set>.tar.gz <set>
   sha256sum scancraft-testdata-<set>.tar.gz; wc -c < scancraft-testdata-<set>.tar.gz
   ```

3. Publish it as a pre-release whose tag is `testdata-<set>` (so it never becomes the app's
   latest release):

   ```bash
   gh release create testdata-<set> scancraft-testdata-<set>.tar.gz --repo Pixelplanet/scancraft \
     --prerelease --title "Test data: <set>" --notes-file notes.md
   ```

4. Add a line `<set> <sha256> <bytes> <url>` to `sets.txt`, describe the set above, and check
   it with `tools/testdata/fetch.sh --dest <empty folder> <set>`. If its folder needs a printed
   variable like `SCANCRAFT_ALIGN_DATA`, add it to the last loop of `fetch.sh`.
