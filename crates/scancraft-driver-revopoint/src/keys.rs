//! The scanner's buttons as they arrive in the frame header (P1 of the 2026-12-11 session plan):
//! header bytes 8..15 ([`crate::media::FrameHeader::key`]), byte 8 the code of the last press.
//! One log line per change, and the change as a [`ScannerKey`] for the app. Nothing is sent to the
//! scanner and the driver does nothing on a press (the app decides, `apps/scancraft/src/scanner_buttons.rs`). Layout and evidence: `docs/protocol/frame-header.md`.

use scancraft_driver::ScannerKey;

/// Frames whose button field only sets the starting value. Revo Scan's `processKeysEvent`
/// (rvcore 0x180113840) stores the value of the first two frames of a stream without acting on it.
const BASELINE_FRAMES: u32 = 2;

/// The longest hold a release is taken as the end of: a release of the code whose down the
/// frame before showed more than this earlier (scanner clock) ends a hold no one makes (the
/// longest seen at the scanner was 3.4 s), so both the earlier release and this press's down were
/// lost, and it is reported as a new press (agent/wifi's rule, kept in the driver).
const RELEASE_WITHIN_MS: u32 = 30_000;

/// The scanner's press time in bytes 12..15 of the field (ms, little-endian).
fn key_time(key: &[u8; 8]) -> u32 {
    u32::from_le_bytes([key[4], key[5], key[6], key[7]])
}

/// Watches one stream's button field.
pub(crate) struct KeyWatch {
    /// What the log calls the stream ("fmt 3/type 4 DepthIrPair 640x512").
    stream: String,
    last: Option<[u8; 8]>,
    /// Frames with a header seen so far.
    frames: u32,
}

impl KeyWatch {
    pub(crate) fn new(stream: String) -> Self {
        Self { stream, last: None, frames: 0 }
    }

    /// Looks at one frame's button field (`None`: the frame had no header). Returns the changes to
    /// report: a field different from the frame before, after the first [`BASELINE_FRAMES`] frames
    /// (the value a stream starts with is the press before it: the field holds the last press).
    ///
    /// A release (level 0) whose press was not seen first (the frame before was not a down of the
    /// same code at most [`RELEASE_WITHIN_MS`] earlier) is reported as the press, then the
    /// release. The transport shows this watch every frame as it arrives ([`KeyTap`]), so this is
    /// only the fallback for a down state no frame that reached the host carried (frames the
    /// scanner could not send, packets lost on the link, a press shorter than a frame). Before the
    /// keys were read ahead of the newest-frame slot, 34 of 808 frames of the 2026-12-11 button
    /// pass were replaced there. The press then carries the release's time. This is the only
    /// "release without its press" rule: the app acts on every down it gets, once.
    pub(crate) fn observe(&mut self, key: Option<[u8; 8]>, device_ms: u32) -> Vec<ScannerKey> {
        let Some(key) = key else { return Vec::new() };
        self.frames = self.frames.saturating_add(1);
        let changed = self.last != Some(key);
        let previous = self.last.replace(key);
        if self.frames <= BASELINE_FRAMES {
            if changed {
                log::info!("scanner key field at stream start (an earlier press, not reported): {} dev_ms={device_ms} {}", describe(&key), self.stream);
            }
            return Vec::new();
        }
        if !changed {
            return Vec::new();
        }
        log::info!(
            "scanner key: {} dev_ms={device_ms} {} (was {})",
            describe(&key),
            self.stream,
            previous.map_or_else(|| "-".to_string(), |p| hex(&p))
        );
        let report = ScannerKey { code: key[0], raw: key, device_ms: device_ms as u64 };
        let press_seen = previous.is_some_and(|p| p[0] == key[0] && p[1] == 1 && key_time(&key).wrapping_sub(key_time(&p)) <= RELEASE_WITHIN_MS);
        if key[0] != 0 && key[1] == 0 && !press_seen {
            let mut down = key;
            down[1] = 1;
            log::info!("scanner key: the press of this release was not seen (its frame was replaced or lost); reported before the release");
            return vec![ScannerKey { code: key[0], raw: down, device_ms: device_ms as u64 }, report];
        }
        vec![report]
    }
}

/// A stream's [`KeyWatch`] with the channel its changes go to. The media transport calls
/// [`KeyTap::observe`] for every frame as it arrives, before the frame waits in a newest-frame
/// slot (or a packet slot) where a newer one may replace it, and also while the stream is paused:
/// a short press holds the down state for only 110-320 ms, a few frames.
pub(crate) struct KeyTap {
    watch: std::sync::Mutex<KeyWatch>,
    tx: tokio::sync::broadcast::Sender<ScannerKey>,
}

impl KeyTap {
    pub(crate) fn new(stream: String, tx: tokio::sync::broadcast::Sender<ScannerKey>) -> Self {
        Self { watch: std::sync::Mutex::new(KeyWatch::new(stream)), tx }
    }

    /// One frame's button field (`None`: the frame had no header).
    pub(crate) fn observe(&self, key: Option<[u8; 8]>, device_ms: u32) {
        let changes = self.watch.lock().map(|mut w| w.observe(key, device_ms)).unwrap_or_default();
        for change in changes {
            let _ = self.tx.send(change);
        }
    }
}

/// `b8=0x9e b9=0x00 b10..11=00 00 b12..15=61 70 d5 bd button=M`.
pub(crate) fn describe(key: &[u8; 8]) -> String {
    let button = scancraft_driver::button_for_code(key[0]).map_or_else(|| "-".to_string(), |b| format!("{b:?}"));
    format!(
        "b8={:#04x} b9={:#04x} b10..11={} b12..15={} button={button}",
        key[0],
        key[1],
        hex(&key[2..4]),
        hex(&key[4..8])
    )
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect::<Vec<_>>().join(" ")
}

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_driver::ScannerButton;

    const M: [u8; 8] = [0x9e, 0, 0, 0, 0x61, 0x70, 0xd5, 0xbd];

    #[test]
    fn the_starting_value_is_not_a_press_and_a_change_is() {
        let mut w = KeyWatch::new("test".into());
        // The latched press from before the stream, over the baseline frames.
        assert_eq!(w.observe(Some(M), 100), vec![]);
        assert_eq!(w.observe(Some(M), 133), vec![]);
        assert_eq!(w.observe(Some(M), 166), vec![], "an unchanged field is no press");
        assert_eq!(w.observe(None, 180), vec![], "a frame without a header changes nothing");
        let play = [0x72, 1, 0, 0, 1, 2, 3, 4];
        let k = w.observe(Some(play), 200);
        assert_eq!(k.len(), 1, "a change is one report");
        assert_eq!((k[0].code, k[0].raw, k[0].device_ms, k[0].button(), k[0].is_down()), (0x72, play, 200, Some(ScannerButton::Play), true));
        assert_eq!(w.observe(Some(play), 233), vec![]);
        // Its release: one report, the press was seen.
        let up = [0x72, 0, 0, 0, 9, 2, 3, 4];
        let k = w.observe(Some(up), 266);
        assert_eq!(k.len(), 1);
        assert!(!k[0].is_down());
        // The same code and level with another time counts as a change (a repeated press).
        let again = [0x72, 1, 0, 0, 1, 2, 3, 5];
        assert_eq!(w.observe(Some(again), 300).len(), 1);
    }

    /// The frame of a short press was replaced in the newest-frame slot: the next frame the watch
    /// sees already holds the release. The press is reported first, then the release.
    #[test]
    fn a_release_without_its_press_reports_the_press_first() {
        let mut w = KeyWatch::new("test".into());
        w.observe(Some([0; 8]), 1);
        w.observe(Some([0; 8]), 2);
        let up = [0x72, 0, 0, 0, 0x82, 0x21, 0xd6, 0xbd];
        let k = w.observe(Some(up), 3);
        assert_eq!(k.len(), 2, "{k:?}");
        assert!(k[0].is_down() && k[0].code == 0x72 && k[0].key_time_ms() == up_time(&up));
        assert_eq!(k[1].raw, up);
        // A release after another button's release (the press of this one missed) as well.
        let minus_up = [0x8b, 0, 0, 0, 0x90, 0x72, 0xd6, 0xbd];
        assert_eq!(w.observe(Some(minus_up), 4).len(), 2);
        // A release after its own press: only the release.
        let plus_down = [0x73, 1, 0, 0, 1, 0, 0, 0];
        let plus_up = [0x73, 0, 0, 0, 2, 0, 0, 0];
        assert_eq!(w.observe(Some(plus_down), 5).len(), 1);
        assert_eq!(w.observe(Some(plus_up), 6).len(), 1);
    }

    /// A release more than 30 s (scanner clock) after the down of the same code the frame before
    /// showed is a new press whose down was missed (and the earlier release too): press, then
    /// release. Within 30 s it ends that hold.
    #[test]
    fn a_release_long_after_the_same_down_is_a_new_press() {
        let mut w = KeyWatch::new("test".into());
        w.observe(Some([0; 8]), 1);
        w.observe(Some([0; 8]), 2);
        let t = |ms: u32| ms.to_le_bytes();
        let field = |level: u8, ms: u32| { let b = t(ms); [0x72, level, 0, 0, b[0], b[1], b[2], b[3]] };
        assert_eq!(w.observe(Some(field(1, 10_000)), 3).len(), 1);
        assert_eq!(w.observe(Some(field(0, 40_000)), 4).len(), 1, "a 30 s hold still ends its press");
        assert_eq!(w.observe(Some(field(1, 50_000)), 5).len(), 1);
        let k = w.observe(Some(field(0, 80_001)), 6);
        assert_eq!(k.len(), 2, "{k:?}");
        assert!(k[0].is_down() && k[0].key_time_ms() == 80_001 && !k[1].is_down());
        // Across the wrap of the scanner clock the hold is measured as well.
        assert_eq!(w.observe(Some(field(1, u32::MAX - 100)), 7).len(), 1);
        assert_eq!(w.observe(Some(field(0, 200)), 8).len(), 1, "301 ms across the wrap");
    }

    /// The tap sends every report of its watch: a release without its press reaches the channel
    /// as the press, then the release (the app acts on the down only, so once).
    #[test]
    fn the_tap_sends_the_missed_press_before_its_release() {
        let (tx, mut rx) = tokio::sync::broadcast::channel(16);
        let tap = KeyTap::new("test".into(), tx);
        tap.observe(Some([0; 8]), 1);
        tap.observe(Some([0; 8]), 2);
        let up = [0x72, 0, 0, 0, 0x82, 0x21, 0xd6, 0xbd];
        tap.observe(Some(up), 3);
        tap.observe(Some(up), 4);
        let first = rx.try_recv().unwrap();
        let second = rx.try_recv().unwrap();
        assert!(first.is_down() && first.code == 0x72, "{first:?}");
        assert!(!second.is_down() && second.raw == up, "{second:?}");
        assert!(rx.try_recv().is_err(), "an unchanged field reports nothing");
    }

    fn up_time(k: &[u8; 8]) -> u32 {
        u32::from_le_bytes([k[4], k[5], k[6], k[7]])
    }

    #[test]
    fn a_change_inside_the_baseline_frames_only_moves_the_baseline() {
        let mut w = KeyWatch::new("test".into());
        assert_eq!(w.observe(Some([0; 8]), 1), vec![]);
        assert_eq!(w.observe(Some(M), 2), vec![]);
        assert_eq!(w.observe(Some(M), 3), vec![]);
    }

    #[test]
    fn the_log_line_names_every_byte() {
        assert_eq!(describe(&M), "b8=0x9e b9=0x00 b10..11=00 00 b12..15=61 70 d5 bd button=M");
        assert!(describe(&[0; 8]).ends_with("button=-"));
    }

    /// Decodes a real raw recording (private, never in the repo) and checks the button field of
    /// every frame. `SCANCRAFT_KEY_RECORDING=<pass>/raw.bin`; `SCANCRAFT_KEY_LAYOUT=ff` (default,
    /// Full-field HD over USB: Y16 640x1024 = DepthIrPair 640x512) or `laser` (Cross Lines +
    /// Marker over USB: YUY2 1280x1024 = IrPair 1280x1024); `SCANCRAFT_KEY_EXPECT=<hex code>`
    /// asserts byte 8 of every frame (the 2026-12-11 Full-field pass: `9e`, its laser pass: `0`).
    /// Prints every change of bytes 8..15 with the device time.
    #[test]
    #[ignore = "needs a private recording: SCANCRAFT_KEY_RECORDING=<pass>/raw.bin"]
    fn the_button_field_of_a_real_recording() {
        use crate::media::{FrameDecoder, FrameLayout, PacketParser};
        use std::io::Read;
        let path = std::env::var("SCANCRAFT_KEY_RECORDING").expect("SCANCRAFT_KEY_RECORDING=<pass>/raw.bin");
        let (layout, w, h) = match std::env::var("SCANCRAFT_KEY_LAYOUT").as_deref() {
            Ok("laser") => (FrameLayout::IrPair, 1280, 1024),
            _ => (FrameLayout::DepthIrPair, 640, 512),
        };
        let expect = std::env::var("SCANCRAFT_KEY_EXPECT").ok().map(|v| u8::from_str_radix(v.trim().trim_start_matches("0x"), 16).expect("hex code"));
        let mut reader = scancraft_driver::recording::open_file(std::path::Path::new(&path)).expect("recording");
        let (mut parser, mut decoder) = (PacketParser::default(), FrameDecoder::new(layout, w, h));
        let (mut frames, mut without_header, mut changes) = (0u64, 0u64, 0u64);
        let mut last: Option<[u8; 8]> = None;
        let mut buf = vec![0u8; 1 << 20];
        loop {
            let n = reader.read(&mut buf).expect("read");
            if n == 0 {
                break;
            }
            parser.push(&buf[..n]);
            while let Some(packet) = parser.next_packet() {
                let frame = decoder.decode(&packet).expect("decode");
                frames += 1;
                let Some(key) = frame.key else {
                    without_header += 1;
                    continue;
                };
                if last != Some(key) {
                    changes += 1;
                    println!("frame {frames} dev_ms {}: {}", frame.device_counter, describe(&key));
                    last = Some(key);
                }
                if let Some(code) = expect {
                    assert_eq!(key[0], code, "frame {frames} dev_ms {}: {}", frame.device_counter, describe(&key));
                }
            }
        }
        println!("{frames} frames, {without_header} without a header, {changes} distinct runs of the button field");
        assert!(frames > 0, "no frame decoded");
        assert_eq!(without_header, 0, "frames without the abcd header");
    }
}
