//! The scanner's buttons as they arrive in the frame header (P1 of the 2026-12-11 session plan):
//! header bytes 8..15 ([`crate::media::FrameHeader::key`]), byte 8 the code of the last press.
//! One log line per change, and the change as a [`ScannerKey`] for the app. Nothing is sent to the
//! scanner and nothing is done on a press. Layout and evidence: `docs/protocol/frame-header.md`.

use scancraft_driver::ScannerKey;

/// Frames whose button field only sets the starting value. Revo Scan's `processKeysEvent`
/// (rvcore 0x180113840) stores the value of the first two frames of a stream without acting on it.
const BASELINE_FRAMES: u32 = 2;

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

    /// Looks at one frame's button field (`None`: the frame had no header). Returns the change to
    /// report: a field different from the frame before, after the first [`BASELINE_FRAMES`] frames
    /// (the value a stream starts with is the press before it: the field holds the last press).
    pub(crate) fn observe(&mut self, key: Option<[u8; 8]>, device_ms: u32) -> Option<ScannerKey> {
        let key = key?;
        self.frames = self.frames.saturating_add(1);
        let changed = self.last != Some(key);
        let previous = self.last.replace(key);
        if self.frames <= BASELINE_FRAMES {
            if changed {
                log::info!("scanner key field at stream start (an earlier press, not reported): {} dev_ms={device_ms} {}", describe(&key), self.stream);
            }
            return None;
        }
        if !changed {
            return None;
        }
        log::info!(
            "scanner key: {} dev_ms={device_ms} {} (was {})",
            describe(&key),
            self.stream,
            previous.map_or_else(|| "-".to_string(), |p| hex(&p))
        );
        Some(ScannerKey { code: key[0], raw: key, device_ms: device_ms as u64 })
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
        let change = self.watch.lock().ok().and_then(|mut w| w.observe(key, device_ms));
        if let Some(change) = change {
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
        assert_eq!(w.observe(Some(M), 100), None);
        assert_eq!(w.observe(Some(M), 133), None);
        assert_eq!(w.observe(Some(M), 166), None, "an unchanged field is no press");
        assert_eq!(w.observe(None, 180), None, "a frame without a header changes nothing");
        let play = [0x72, 0, 0, 0, 1, 2, 3, 4];
        let k = w.observe(Some(play), 200).expect("a change is a press");
        assert_eq!((k.code, k.raw, k.device_ms, k.button()), (0x72, play, 200, Some(ScannerButton::Play)));
        assert_eq!(w.observe(Some(play), 233), None);
        // The same code with other bytes 9..15 counts as a change (a repeated press, if those
        // bytes turn out to be a press counter or time).
        let again = [0x72, 0, 0, 0, 1, 2, 3, 5];
        assert!(w.observe(Some(again), 266).is_some());
    }

    #[test]
    fn a_change_inside_the_baseline_frames_only_moves_the_baseline() {
        let mut w = KeyWatch::new("test".into());
        assert_eq!(w.observe(Some([0; 8]), 1), None);
        assert_eq!(w.observe(Some(M), 2), None);
        assert_eq!(w.observe(Some(M), 3), None);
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
