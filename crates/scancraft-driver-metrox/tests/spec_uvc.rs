//! Spec for `uvc`: payload reassembly, probe/commit, Y16 descriptor parsing.

use scancraft_driver_metrox::uvc::*;

fn pkt(info: u8, data: &[u8]) -> Vec<u8> {
    let mut p = vec![2u8, info | 0x80];
    p.extend_from_slice(data);
    p
}

/// Splits `frame` into packets of `chunk` data bytes with the given FID, EOF on the last one.
fn packets(frame: &[u8], chunk: usize, fid: u8, eof: bool) -> Vec<Vec<u8>> {
    let chunks: Vec<&[u8]> = frame.chunks(chunk).collect();
    let n = chunks.len();
    chunks
        .into_iter()
        .enumerate()
        .map(|(i, c)| pkt(fid | if eof && i + 1 == n { HEADER_EOF } else { 0 }, c))
        .collect()
}

fn feed(a: &mut PayloadAssembler, ps: &[Vec<u8>]) -> Vec<Vec<u8>> {
    ps.iter().flat_map(|p| a.push(p)).collect()
}

#[test]
fn frames_split_by_eof_are_reassembled() {
    let f1: Vec<u8> = (0..1000u32).map(|i| i as u8).collect();
    let f2: Vec<u8> = (0..1000u32).map(|i| (i * 7) as u8).collect();
    let mut a = PayloadAssembler::new(1000);
    let mut out = feed(&mut a, &packets(&f1, 300, 0, true));
    out.extend(feed(&mut a, &packets(&f2, 300, 1, true)));
    assert_eq!(out, vec![f1, f2]);
    assert_eq!((a.completed(), a.dropped(), a.bad_packets()), (2, 0, 0));
}

#[test]
fn fid_toggle_ends_a_frame_without_eof() {
    let f1 = vec![1u8; 600];
    let f2 = vec![2u8; 600];
    let mut a = PayloadAssembler::new(600);
    let mut out = feed(&mut a, &packets(&f1, 200, 0, false));
    assert!(out.is_empty(), "no EOF yet: nothing completes");
    out.extend(feed(&mut a, &packets(&f2, 200, 1, false)));
    assert_eq!(out, vec![f1.clone()]);
    // a header-only packet with the next FID completes f2
    out.extend(a.push(&pkt(0, &[])));
    assert_eq!(out, vec![f1, f2]);
}

#[test]
fn header_only_eof_packets_do_not_create_frames() {
    // what the MetroX sends between frames: 2-byte packets with EOF and alternating FID
    let mut a = PayloadAssembler::new(100);
    for i in 0..10u8 {
        assert!(a.push(&[2, 0x82 | (i & 1)]).is_empty());
    }
    assert_eq!((a.completed(), a.dropped()), (0, 0));
}

#[test]
fn short_err_and_oversized_frames_are_dropped() {
    let mut a = PayloadAssembler::new(500);
    // short: 400 of 500 bytes then EOF
    assert!(feed(&mut a, &packets(&vec![3u8; 400], 200, 0, true)).is_empty());
    assert_eq!(a.dropped(), 1);
    // ERR bit anywhere in the frame
    let mut ps = packets(&vec![4u8; 500], 250, 1, true);
    ps[0][1] |= HEADER_ERR;
    assert!(feed(&mut a, &ps).is_empty());
    assert_eq!(a.dropped(), 2);
    // too long
    assert!(feed(&mut a, &packets(&vec![5u8; 600], 200, 0, true)).is_empty());
    assert_eq!(a.dropped(), 3);
    // and a good one after all that
    let good = vec![6u8; 500];
    assert_eq!(feed(&mut a, &packets(&good, 100, 1, true)), vec![good]);
    assert_eq!(a.completed(), 1);
}

#[test]
fn bad_headers_are_counted_and_ignored() {
    let mut a = PayloadAssembler::new(4);
    assert!(a.push(&[]).is_empty());
    assert!(a.push(&[2]).is_empty());
    assert!(a.push(&[1, 0x80, 9, 9]).is_empty()); // header length < 2
    assert!(a.push(&[12, 0x80, 9, 9]).is_empty()); // header length > packet
    assert_eq!(a.bad_packets(), 2);
    // longer headers (PTS/SCR present) are skipped correctly
    let mut p = vec![12u8, 0x80 | HEADER_EOF | 0x0C];
    p.extend_from_slice(&[0; 10]);
    p.extend_from_slice(&[7, 8, 9, 10]);
    assert_eq!(a.push(&p), vec![vec![7, 8, 9, 10]]);
}

#[test]
fn reset_forgets_the_partial_frame() {
    let mut a = PayloadAssembler::new(400);
    feed(&mut a, &packets(&vec![1u8; 200], 100, 0, false));
    a.reset();
    let f = vec![9u8; 400];
    assert_eq!(feed(&mut a, &packets(&f, 100, 1, true)), vec![f]);
    assert_eq!(a.dropped(), 0, "a reset discards, it does not count as a dropped frame");
}

#[test]
fn probe_commit_block_layout() {
    let b = probe_commit(Y16_FORMAT_INDEX, 1, FRAME_INTERVAL_5FPS);
    assert_eq!(b.len(), 26);
    assert_eq!(&b[..8], &[1, 0, 2, 1, 0x80, 0x84, 0x1e, 0]);
    assert!(b[8..].iter().all(|&x| x == 0));
    let mut answer = b;
    answer[18..22].copy_from_slice(&960_000u32.to_le_bytes());
    answer[22..26].copy_from_slice(&30_720u32.to_le_bytes());
    assert_eq!(probe_sizes(&answer), (960_000, 30_720));
}

fn format_desc(index: u8, guid: &[u8; 16], nframes: u8) -> Vec<u8> {
    let mut d = vec![27, 0x24, 0x04, index, nframes];
    d.extend_from_slice(guid);
    d.extend_from_slice(&[16, 1, 0, 0, 0, 0]);
    assert_eq!(d.len(), 27);
    d
}

fn frame_desc(index: u8, w: u16, h: u16) -> Vec<u8> {
    let mut d = vec![30, 0x24, 0x05, index, 0];
    d.extend_from_slice(&w.to_le_bytes());
    d.extend_from_slice(&h.to_le_bytes());
    d.extend_from_slice(&[0; 4 + 4 + 4]); // bit rates, max frame size
    d.extend_from_slice(&2_000_000u32.to_le_bytes()); // default interval
    d.push(1); // one discrete interval
    d.extend_from_slice(&2_000_000u32.to_le_bytes());
    assert_eq!(d.len(), 30);
    d
}

const GUID_YUY2: [u8; 16] = [0x59, 0x55, 0x59, 0x32, 0x00, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0xAA, 0x00, 0x38, 0x9B, 0x71];

fn metrox_like_extra() -> Vec<u8> {
    let mut e = vec![14, 0x24, 0x01, 2, 0, 0, 0x82, 0, 0, 0, 0, 0, 0, 0]; // VS_INPUT_HEADER (content irrelevant)
    e.extend(format_desc(1, &GUID_YUY2, 1));
    e.extend(frame_desc(1, 1600, 1200));
    e.extend(format_desc(2, &GUID_Y16, 6));
    for (i, (w, h)) in [(800, 600), (800, 1200), (800, 1800), (1600, 1200), (1600, 2400), (1600, 3600)].into_iter().enumerate() {
        e.extend(frame_desc(i as u8 + 1, w, h));
    }
    e.extend([6, 0x24, 0x0D, 1, 1, 4]); // colour matching descriptor
    e
}

#[test]
fn y16_frames_are_found_among_other_formats() {
    let f = find_y16_format(&metrox_like_extra()).expect("Y16 present");
    assert_eq!(f.format_index, 2);
    assert_eq!(
        f.frames,
        vec![(1, 800, 600), (2, 800, 1200), (3, 800, 1800), (4, 1600, 1200), (5, 1600, 2400), (6, 1600, 3600)]
    );
    assert!(is_metrox_y16(&f));
}

#[test]
fn a_pop4_like_y16_format_is_not_a_metrox() {
    let mut e = format_desc(3, &GUID_Y16, 4);
    for (i, (w, h)) in [(640, 512), (640, 1024), (640, 2560), (1920, 512)].into_iter().enumerate() {
        e.extend(frame_desc(i as u8 + 1, w, h));
    }
    let f = find_y16_format(&e).unwrap();
    assert_eq!(f.format_index, 3);
    assert!(!is_metrox_y16(&f));
    assert_eq!(find_y16_format(&format_desc(1, &GUID_YUY2, 0)), None);
}

#[test]
fn malformed_descriptors_never_panic() {
    let e = metrox_like_extra();
    for cut in 0..e.len() {
        let _ = find_y16_format(&e[..cut]);
    }
    let _ = find_y16_format(&[0, 0, 0, 0]);
    let _ = find_y16_format(&[2, 0x24]);
    let _ = find_y16_format(&[255, 0x24, 0x05, 1]);
    let _ = find_y16_format(&[6, 0x24, 0x05, 1, 0, 0]); // frame descriptor too short for w/h
    let _ = find_y16_format(&[3, 0x24, 0x04]); // format descriptor without even bFormatIndex
}

#[test]
fn a_short_record_never_reads_into_the_next_one() {
    // A VS_FORMAT_UNCOMPRESSED record whose bLength (20) is one byte short of the guidFormat
    // (21 bytes in): the missing last GUID byte sits in the next record. Reading past bLength
    // would find a Y16 format here; bounded by bLength, there is none.
    let mut e = vec![20, 0x24, 0x04, 2, 6];
    e.extend_from_slice(&GUID_Y16[..15]);
    e.push(GUID_Y16[15]); // first byte of the "next record", completes the GUID across the boundary
    e.extend_from_slice(&[0; 8]);
    assert_eq!(find_y16_format(&e), None);
    // the same bytes as one proper 21-byte record do find the format
    let mut full = vec![21, 0x24, 0x04, 2, 6];
    full.extend_from_slice(&GUID_Y16);
    assert_eq!(find_y16_format(&full).map(|f| f.format_index), Some(2));
    // a frame descriptor shorter than 9 bytes contributes no frame, even when the bytes
    // for w/h would be readable in the next record
    let mut mixed = format_desc(2, &GUID_Y16, 1);
    mixed.extend_from_slice(&[6, 0x24, 0x05, 1, 0, 0]); // bLength 6: no room for w/h
    mixed.extend_from_slice(&frame_desc(2, 800, 600));
    let f = find_y16_format(&mixed).expect("Y16 present");
    assert_eq!(f.frames, vec![(2, 800, 600)], "the short frame record is skipped, not read across");
}
