# Compressed raw recordings (2026-12-10, agent pool, branch `agent/j-20261210-153546-9e81`)

Format, codec choice, measurements and the reading API are in
[architecture/scan-sessions.md](../architecture/scan-sessions.md) §8 "Compressed raw recordings";
this page is the short record of what changed and what is still open.

**Changed**

- `crates/scancraft-driver/src/recording/` (was `recording.rs`): `mod.rs` (recorder: input queue,
  2-4 compression threads, in-order writer thread, counters), `container.rs` (chunked format,
  `RecordReader`, `unpack`), `synth.rs` (synthetic laser / noise / bright frames).
- Readers: `recording::{open_span, open_file, read_file}`, `offline::decode_recording*`,
  `mock::decode_recording*`, the app's replay (`segment_reader`), nine analysis examples that read a
  recording as bytes.
- Example `record_compress` (ratio and MB/s per frame kind and thread count, and a paced 104 fps run).
- `capture.json` `recording` block: optional `bytes_in`, `records_compressed`, `compression_ratio`,
  `container`.

**Open**

- The real sensor's noise decides the ratio: look at `compression_ratio` of the next real laser
  recording. If the SSD still cannot keep up, raise the zstd level or the thread count (both are
  in one place: `container::ZSTD_LEVEL`, `RecorderOptions`).
- `zstd-sys` (C) was built on Linux only; the workspace already builds `libsqlite3-sys` the same
  way for Windows, but an MSVC build of this branch was not run here.
- The Save card still shows the file size only; the ratio is in capture.json, not in the UI.
- External tools that open `raw.bin` as bytes need `RecordReader` or `SCANCRAFT_RECORD_COMPRESS=0`.
