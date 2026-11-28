# agent-pool worker setup for ScanCraft

`setup.sh` (run before every job; idempotent, no builds) installs on a Debian 13 x86_64 worker:

- apt: `build-essential pkg-config git curl ca-certificates` (only when `cc`/`make`/`pkg-config`/`git`/`curl` are missing)
- Rust stable (rustup, minimal profile; 1.100.1 when written), added to `/etc/sandbox-persistent.sh`
- `cargo fetch --locked` (all crates, including the Windows-only ones)

No X11/Wayland/GTK/GPU packages are needed: the whole workspace, including the egui/wgpu app
`apps/scancraft` and `scancraft-segment`, compiles and links on Linux as is.

After setup in a new shell: `. ~/.cargo/env`. Use a target dir outside the repo, for example
`export CARGO_TARGET_DIR=$HOME/target`, and `-j$(nproc)`.

## What works

- `cargo build --release --workspace`: builds.
- `cargo test --release --workspace --no-fail-fast`: 558 passed, 2 failed, 16 ignored.
  GPU, display, scanner and local-data tests are `#[ignore]`d.
- Library crates `-p scancraft-mesh -p scancraft-align -p scancraft-fusion -p scancraft-io -p scancraft-synth`:
  251 passed, 0 failed, 8 ignored.

## Known failures on Linux (test code, not the build)

- `scancraft cli::tests::a_project_path_opens_and_the_flags_keep_working`: asserts a Windows path
  (`C:\Scans\...`) stays unchanged; on Linux it is treated as relative and gets the cwd prefixed.
- `scancraft app::tests::turntable_passes_with_feature_and_marker_tracking_record_their_region_replay_and_align_with_a_handheld_pass`:
  replay rotation difference 0.040 deg against a limit of 0.01 deg (translation 8e-5 mm is fine);
  looks like floating-point differences between platforms.

## Times (4 cores, 9 GB RAM, `-j4`, cold target dir, crates already fetched)

- library crate tests (build + run): 3 min 28 s
- `cargo build --release --workspace`: 6 min 00 s (incremental after the library test build)
- `cargo test --release --workspace`: 13 min 50 s (includes building test binaries; app tests run ~50 s)
- `cargo fetch`: about 35 s
