//! Offline: the in-band `abcd` frame header of a recorded POP 4 pass, for the scanner buttons
//! (session plan P8). Reads `raw.bin` (either recording form, through
//! `scancraft_driver::recording`), finds the header of every frame in every stream format and
//! prints one line each time header bytes 8..15 change (16..19 are pixel-like in the
//! Cross Lines YUY2 frames, so they are printed but not compared), with the device time (`dev_ms`, the u32
//! at byte 20) in the same shape as the driver's live `scanner key:` log line, so the two can be
//! compared.
//!
//! Where the header sits:
//! - QuickLZ packets (Wi-Fi, every format but the JPEG ones) and the stored packets of USB
//!   recordings (Full-field, VCSEL slots, Hybrid, Cross Lines YUY2): at the start of the
//!   decompressed frame (searched in the first 4 KB if not at 0; the offset is printed);
//! - JPEG packets (Wi-Fi Hybrid HD, the laser modes' JPEG IR pair): after the JPEG end marker.
//!
//! Revo's key map (rvcore 0x1805f3b00): byte 8 = 0x72 Play, 0x9E M, 0x73 / 0x8B + or -.
//! Opens no scanner; only reads the file. Recordings stay out of the repository.
//!
//! `cargo run --release -p scancraft-driver-revopoint --example frame_header_keys -- <raw.bin> [--stats] [--all]`
//! `--stats` adds per-byte statistics of bytes 4..27; `--all` prints every frame's line.

use scancraft_driver_revopoint::{decompress_quicklz_level1, PacketParser};
use std::collections::BTreeMap;
use std::io::Read;

const USAGE: &str = "usage: frame_header_keys <raw.bin> [--stats] [--all]";

fn key_name(b8: u8) -> &'static str {
    match b8 {
        0x00 => "",
        0x72 => " (Play)",
        0x9e => " (M)",
        0x73 | 0x60 => " (+/- code 3)",
        0x8b | 0x55 => " (+/- code 4)",
        _ => " (?)",
    }
}

/// Header bytes (at least 28) of one packet, with where they were found.
fn header_of(packet: &[u8], scratch: &mut Vec<u8>) -> Result<(Vec<u8>, String), String> {
    if packet.len() >= 3 && packet[..3] == [0xff, 0xd8, 0xff] {
        let eoi = packet
            .windows(6)
            .rposition(|w| w == [0xff, 0xd9, b'a', b'b', b'c', b'd'])
            .ok_or("JPEG packet without an abcd trailer after its end marker")?;
        let h = &packet[eoi + 2..];
        if h.len() < 28 {
            return Err(format!("JPEG trailer only {} bytes", h.len()));
        }
        return Ok((h[..h.len().min(84)].to_vec(), "jpeg-trailer".into()));
    }
    if packet.len() < 9 {
        return Err("packet too short".into());
    }
    let flags = packet[0];
    let hdr = if flags & 2 != 0 { 9 } else { 3 };
    let (data, kind): (&[u8], &str) = if flags & 1 == 0 {
        (&packet[hdr..], "stored")
    } else {
        let len = if hdr == 9 { u32::from_le_bytes(packet[5..9].try_into().unwrap()) as usize } else { u16::from_le_bytes([packet[3], packet[4]]) as usize };
        scratch.resize(len, 0);
        let n = decompress_quicklz_level1(packet, scratch).map_err(|e| format!("QuickLZ: {e}"))?;
        (&scratch[..n], "quicklz")
    };
    let at = if data.starts_with(b"abcd") {
        0
    } else {
        data[..data.len().min(4096)].windows(4).position(|w| w == b"abcd").ok_or(format!("{kind} frame of {} bytes without abcd in its first 4 KB", data.len()))?
    };
    let h = &data[at..];
    if h.len() < 28 {
        return Err("header cut off".into());
    }
    Ok((h[..h.len().min(84)].to_vec(), format!("{kind} {}B @{at}", data.len())))
}

fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect::<Vec<_>>().join(" ")
}

fn main() -> std::process::ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(path) = args.first().filter(|a| !a.starts_with("--")) else {
        eprintln!("{USAGE}");
        return std::process::ExitCode::from(2);
    };
    let stats = args.iter().any(|a| a == "--stats");
    let all = args.iter().any(|a| a == "--all");
    if let Some(bad) = args.iter().skip(1).find(|a| *a != "--stats" && *a != "--all") {
        eprintln!("unknown option {bad}\n{USAGE}");
        return std::process::ExitCode::from(2);
    }
    let mut reader = match scancraft_driver::recording::open_file(std::path::Path::new(path)) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("{path}: {e}");
            return std::process::ExitCode::FAILURE;
        }
    };
    let mut parser = PacketParser::default();
    let mut buf = vec![0u8; 8 << 20];
    let mut scratch = Vec::new();
    let (mut frames, mut bad, mut changes) = (0usize, 0usize, 0usize);
    let mut prev: Option<Vec<u8>> = None;
    let (mut first_ms, mut last_ms, mut prev_ms) = (None::<u32>, 0u32, 0u32);
    let mut kinds: BTreeMap<String, usize> = BTreeMap::new();
    let mut per_byte: Vec<BTreeMap<u8, usize>> = vec![BTreeMap::new(); 28];
    let mut codes: BTreeMap<String, usize> = BTreeMap::new();
    loop {
        let n = match reader.read(&mut buf) {
            Ok(0) => break,
            Ok(n) => n,
            Err(e) => {
                eprintln!("reading {path}: {e}");
                break;
            }
        };
        parser.push(&buf[..n]);
        while let Some(packet) = parser.next_packet() {
            match header_of(&packet, &mut scratch) {
                Err(e) => {
                    bad += 1;
                    if bad <= 5 {
                        eprintln!("packet {}: {e}", frames + bad);
                    }
                }
                Ok((h, kind)) => {
                    frames += 1;
                    let dev_ms = u32::from_le_bytes(h[20..24].try_into().unwrap());
                    first_ms.get_or_insert(dev_ms);
                    last_ms = dev_ms;
                    *kinds.entry(kind.split(' ').next().unwrap_or("").to_string()).or_default() += 1;
                    for (i, m) in per_byte.iter_mut().enumerate().skip(4) {
                        *m.entry(h[i]).or_default() += 1;
                    }
                    *codes.entry(hex(&h[8..16])).or_default() += 1;
                    let key = h[8..16].to_vec();
                    let changed = prev.as_ref() != Some(&key);
                    if changed || all {
                        if changed {
                            changes += 1;
                        }
                        let since = if prev.is_some() { format!("+{} ms", dev_ms.wrapping_sub(prev_ms)) } else { "first".into() };
                        println!(
                            "frame {frames:6} t={:8.3} s dev_ms={dev_ms} ({since}) scanner key: b8=0x{:02x}{} b9=0x{:02x} b10..11={} b12..15={} b16..19={} [{kind}]",
                            dev_ms.wrapping_sub(first_ms.unwrap_or(dev_ms)) as f64 / 1000.0,
                            h[8],
                            key_name(h[8]),
                            h[9],
                            hex(&h[10..12]),
                            hex(&h[12..16]),
                            hex(&h[16..20])
                        );
                        if changed {
                            prev_ms = dev_ms;
                        }
                        prev = Some(key);
                    }
                }
            }
        }
    }
    println!(
        "{frames} frames, {bad} packets without a header, {changes} runs of equal bytes 8..15, dev_ms {}..{last_ms} ({:.1} s); packet kinds {kinds:?}",
        first_ms.unwrap_or(0),
        last_ms.wrapping_sub(first_ms.unwrap_or(0)) as f64 / 1000.0
    );
    let mut top: Vec<_> = codes.into_iter().collect();
    top.sort_by_key(|e| std::cmp::Reverse(e.1));
    for (code, n) in top.iter().take(8) {
        println!("  {n:6} x bytes 8..15 = {code}");
    }
    if stats {
        for (i, m) in per_byte.iter().enumerate().skip(4) {
            let mut v: Vec<_> = m.iter().collect();
            v.sort_by(|a, b| b.1.cmp(a.1));
            let top: Vec<String> = v.iter().take(4).map(|(b, n)| format!("0x{b:02x}:{n}")).collect();
            println!("  byte {i:2}: {} distinct, top {}", m.len(), top.join(" "));
        }
    }
    std::process::ExitCode::SUCCESS
}

#[cfg(test)]
mod tests {
    use super::header_of;

    fn header(b8: u8, ms: u32) -> Vec<u8> {
        let mut h = vec![0u8; 84];
        h[..4].copy_from_slice(b"abcd");
        h[8] = b8;
        h[20..24].copy_from_slice(&ms.to_le_bytes());
        h
    }

    #[test]
    fn finds_the_header_of_a_stored_usb_packet() {
        let mut frame = header(0x72, 1234);
        frame.resize(4096, 7);
        let mut packet = vec![0x02];
        packet.extend_from_slice(&((9 + frame.len()) as u32).to_le_bytes());
        packet.extend_from_slice(&(frame.len() as u32).to_le_bytes());
        packet.extend_from_slice(&frame);
        let (h, kind) = header_of(&packet, &mut Vec::new()).unwrap();
        assert_eq!((h[8], u32::from_le_bytes(h[20..24].try_into().unwrap())), (0x72, 1234));
        assert!(kind.starts_with("stored"), "{kind}");
    }

    #[test]
    fn finds_the_header_after_the_jpeg_end_marker() {
        let mut packet = vec![0xff, 0xd8, 0xff, 0xe0, 1, 2, 0xff, 0xd9, 9, 9, 0xff, 0xd9];
        packet.extend_from_slice(&header(0x9e, 99));
        let (h, kind) = header_of(&packet, &mut Vec::new()).unwrap();
        assert_eq!((h[8], kind.as_str()), (0x9e, "jpeg-trailer"));
    }
}
