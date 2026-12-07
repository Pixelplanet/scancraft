//! Optional binary recording of live AI object masks and prompts (`pass-<id>/live_mask.bin`),
//! so AI-masked sessions replay deterministically without running SAM 2.1 again and post-scan
//! AI segmentation can start from the live object selection.

use std::fs::File;
use std::io::{BufReader, BufWriter, Read, Write};
use std::path::Path;

use crate::{fsutil, IoError};

pub const LIVE_MASK_MAGIC: &[u8; 8] = b"SCLMASK\0";
/// Version 1 files hold tags 1-3 (a mask is found by its device frame, a gate always tracked on
/// the masked depth). Version 2 adds tags 4 and 5: masks with a sequence number and gates that
/// name the mask by it and say what the tracker saw. Both versions are read.
pub const LIVE_MASK_VERSION: u32 = 2;

const TAG_PROMPT: u8 = 1;
const TAG_MASK: u8 = 2;
const TAG_GATE: u8 = 3;
const TAG_MASK_SEQ: u8 = 4;
const TAG_GATE_V2: u8 = 5;

/// Largest mask image a file may declare (SAM masks are 640x512 or 1024x1024).
pub const MAX_MASK_SIDE: u32 = 8192;
/// Largest number of pixels of one mask (a corrupt width/height must not allocate gigabytes).
pub const MAX_MASK_PIXELS: usize = 16 << 20;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum PromptKind {
    Reset = 0,
    Include = 1,
    Exclude = 2,
    Box = 3,
}

impl PromptKind {
    fn from_u8(v: u8) -> Result<Self, IoError> {
        match v {
            0 => Ok(Self::Reset),
            1 => Ok(Self::Include),
            2 => Ok(Self::Exclude),
            3 => Ok(Self::Box),
            other => Err(IoError::Parse(format!("unknown live mask prompt kind {other}"))),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum GateDecision {
    Hold = 0,
    Masked = 1,
    TrackOnly = 2,
}

impl GateDecision {
    fn from_u8(v: u8) -> Result<Self, IoError> {
        match v {
            0 => Ok(Self::Hold),
            1 => Ok(Self::Masked),
            2 => Ok(Self::TrackOnly),
            other => Err(IoError::Parse(format!("unknown live mask gate decision {other}"))),
        }
    }
}

/// What the tracker registered a frame on while the live mask was on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum TrackBasis {
    /// The depth cut to the object (the object moves, the background is static: a turntable).
    #[default]
    Object = 0,
    /// The whole depth image; only the fused geometry is cut to the object (the scanner moves in
    /// a static scene).
    Scene = 1,
    /// What every file of version 1 recorded (it knew no choice): the cut always replaced the
    /// depth the tracker saw, also with a turntable filter. Only read from old files, never written.
    Legacy = 2,
}

impl TrackBasis {
    fn from_u8(v: u8) -> Result<Self, IoError> {
        match v {
            0 => Ok(Self::Object),
            1 => Ok(Self::Scene),
            2 => Ok(Self::Legacy),
            other => Err(IoError::Parse(format!("unknown live mask track basis {other}"))),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum LiveMaskEvent {
    Prompt {
        segment: u32,
        frame_index: u64,
        timestamp_ms: u64,
        kind: PromptKind,
        /// Normalized `(nx, ny, 0, 0)` for clicks, `(nx0, ny0, nx1, ny1)` for boxes.
        coords: [f32; 4],
    },
    Mask {
        segment: u32,
        /// Counts the masks of a session in the order they were taken (the first is 0). A Gate
        /// names the mask it used by this number: two masks may answer the same device frame (a
        /// new click on a frame that was already segmented). Files of version 1 have no numbers;
        /// the reader numbers their masks by position.
        seq: u64,
        device_index: u64,
        timestamp_ms: u64,
        tracking: bool,
        iou: f32,
        width: u32,
        height: u32,
        /// Byte-RLE of binarized SAM mask (`fg > 127` encoded with MSB `1`, `bg` with `0`).
        mask_rle: Vec<u8>,
    },
    Gate {
        segment: u32,
        frame_index: u64,
        decision: GateDecision,
        /// The device frame the mask was computed for.
        mask_device_index: u64,
        /// The `seq` of the mask the decision used (`u64::MAX`: none). Files of version 1 name
        /// the mask by its device frame only; the reader fills this in with the newest mask of
        /// that frame recorded before the gate.
        mask_seq: u64,
        erode_px: u8,
        /// What the tracker saw of this frame.
        basis: TrackBasis,
    },
}

/// `Gate::mask_seq` of a decision that used no mask.
pub const NO_MASK_SEQ: u64 = u64::MAX;

/// Encodes a row-major `0..=255` mask (`> 127` is foreground) into compact byte RLE.
/// Each byte encodes `(fg_bit << 7) | (run_len as u8)` with `run_len in 1..=127`.
pub fn encode_mask_rle(data: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(data.len() / 64 + 8);
    let mut i = 0;
    while i < data.len() {
        let fg = data[i] > 127;
        let mut run = 1usize;
        while i + run < data.len() && run < 127 && (data[i + run] > 127) == fg {
            run += 1;
        }
        out.push(((u8::from(fg)) << 7) | (run as u8));
        i += run;
    }
    out
}

/// Decodes byte RLE back into `0` / `255` grayscale mask bytes of exact `expected_len`.
///
/// `expected_len` is what the caller took from a file, so it is not trusted: the run bytes are
/// summed first (a run is at most 127 pixels) and nothing is allocated for a length the data
/// cannot reach.
pub fn decode_mask_rle(rle: &[u8], expected_len: usize) -> Result<Vec<u8>, IoError> {
    if expected_len > MAX_MASK_PIXELS {
        return Err(IoError::Parse(format!("live_mask image of {expected_len} pixels is larger than any mask")));
    }
    let mut total = 0usize;
    for &b in rle {
        let run = (b & 0x7F) as usize;
        if run == 0 {
            return Err(IoError::Parse("invalid zero-length RLE run in live_mask.bin".into()));
        }
        total += run;
    }
    if total > expected_len {
        return Err(IoError::Parse(format!("live_mask RLE decoded length exceeds expected {expected_len}")));
    }
    if total != expected_len {
        return Err(IoError::Truncated(format!("live_mask RLE decoded {total} bytes, expected {expected_len}")));
    }
    let mut out = Vec::with_capacity(expected_len);
    for &b in rle {
        let val = if (b & 0x80) != 0 { 255 } else { 0 };
        out.resize(out.len() + (b & 0x7F) as usize, val);
    }
    Ok(out)
}

pub fn write_live_masks(path: &Path, events: &[LiveMaskEvent]) -> Result<(), IoError> {
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir)?;
    }
    fsutil::atomic_write_with(path, |w| {
        let mut bw = BufWriter::new(w);
        bw.write_all(LIVE_MASK_MAGIC)?;
        bw.write_all(&LIVE_MASK_VERSION.to_le_bytes())?;
        for ev in events {
            match ev {
                LiveMaskEvent::Prompt { segment, frame_index, timestamp_ms, kind, coords } => {
                    bw.write_all(&[TAG_PROMPT])?;
                    bw.write_all(&segment.to_le_bytes())?;
                    bw.write_all(&frame_index.to_le_bytes())?;
                    bw.write_all(&timestamp_ms.to_le_bytes())?;
                    bw.write_all(&[*kind as u8])?;
                    for c in coords {
                        bw.write_all(&c.to_le_bytes())?;
                    }
                }
                LiveMaskEvent::Mask { segment, seq, device_index, timestamp_ms, tracking, iou, width, height, mask_rle } => {
                    bw.write_all(&[TAG_MASK_SEQ])?;
                    bw.write_all(&segment.to_le_bytes())?;
                    bw.write_all(&seq.to_le_bytes())?;
                    bw.write_all(&device_index.to_le_bytes())?;
                    bw.write_all(&timestamp_ms.to_le_bytes())?;
                    bw.write_all(&[u8::from(*tracking)])?;
                    bw.write_all(&iou.to_le_bytes())?;
                    bw.write_all(&width.to_le_bytes())?;
                    bw.write_all(&height.to_le_bytes())?;
                    bw.write_all(&(mask_rle.len() as u32).to_le_bytes())?;
                    bw.write_all(mask_rle)?;
                }
                LiveMaskEvent::Gate { segment, frame_index, decision, mask_device_index, mask_seq, erode_px, basis } => {
                    bw.write_all(&[TAG_GATE_V2])?;
                    bw.write_all(&segment.to_le_bytes())?;
                    bw.write_all(&frame_index.to_le_bytes())?;
                    bw.write_all(&[*decision as u8])?;
                    bw.write_all(&mask_device_index.to_le_bytes())?;
                    bw.write_all(&mask_seq.to_le_bytes())?;
                    bw.write_all(&[*erode_px, *basis as u8])?;
                }
            }
        }
        bw.flush()?;
        Ok(())
    })
}

pub fn read_live_masks(path: &Path) -> Result<Vec<LiveMaskEvent>, IoError> {
    let f = File::open(path)?;
    let size = f.metadata().map(|m| m.len()).unwrap_or(u64::MAX);
    let mut r = BufReader::new(f);
    let mut magic = [0u8; 8];
    r.read_exact(&mut magic).map_err(|e| IoError::Truncated(e.to_string()))?;
    if &magic != LIVE_MASK_MAGIC {
        return Err(IoError::Parse(format!("{}: invalid live_mask.bin magic", path.display())));
    }
    let version = read_u32(&mut r)?;
    if !(1..=LIVE_MASK_VERSION).contains(&version) {
        return Err(IoError::Unsupported(format!("{}: unsupported live_mask.bin version {version}", path.display())));
    }
    let mut out: Vec<LiveMaskEvent> = Vec::new();
    // Version 1: masks are numbered by position, gates find theirs by the device frame.
    let mut next_seq = 0u64;
    let mut newest_of_frame: std::collections::HashMap<(u32, u64), u64> = std::collections::HashMap::new();
    loop {
        let mut tag = [0u8; 1];
        if r.read(&mut tag)? == 0 {
            break;
        }
        match tag[0] {
            TAG_PROMPT => {
                let segment = read_u32(&mut r)?;
                let frame_index = read_u64(&mut r)?;
                let timestamp_ms = read_u64(&mut r)?;
                let kind = PromptKind::from_u8(read_u8(&mut r)?)?;
                let coords = [read_f32(&mut r)?, read_f32(&mut r)?, read_f32(&mut r)?, read_f32(&mut r)?];
                out.push(LiveMaskEvent::Prompt { segment, frame_index, timestamp_ms, kind, coords });
            }
            tag @ (TAG_MASK | TAG_MASK_SEQ) => {
                let segment = read_u32(&mut r)?;
                let seq_in_file = if tag == TAG_MASK_SEQ { Some(read_u64(&mut r)?) } else { None };
                let device_index = read_u64(&mut r)?;
                let timestamp_ms = read_u64(&mut r)?;
                let tracking = read_u8(&mut r)? != 0;
                let iou = read_f32(&mut r)?;
                let width = read_u32(&mut r)?;
                let height = read_u32(&mut r)?;
                let rle_len = read_u32(&mut r)? as usize;
                // A corrupt header must not allocate: the sides and the pixel count are bounded,
                // and the run data cannot be longer than the file has left.
                if width > MAX_MASK_SIDE || height > MAX_MASK_SIDE || (width as usize) * (height as usize) > MAX_MASK_PIXELS {
                    return Err(IoError::Parse(format!("{}: live_mask image of {width}x{height} pixels is not a mask", path.display())));
                }
                let max_rle = (width as usize) * (height as usize) + 4;
                if rle_len > max_rle || (rle_len as u64) > size {
                    return Err(IoError::Parse(format!("live_mask record length {rle_len} exceeds the image or the file")));
                }
                let mut mask_rle = vec![0u8; rle_len];
                r.read_exact(&mut mask_rle).map_err(|e| IoError::Truncated(e.to_string()))?;
                let seq = seq_in_file.unwrap_or(next_seq);
                next_seq = next_seq.max(seq.saturating_add(1));
                newest_of_frame.insert((segment, device_index), seq);
                out.push(LiveMaskEvent::Mask { segment, seq, device_index, timestamp_ms, tracking, iou, width, height, mask_rle });
            }
            tag @ (TAG_GATE | TAG_GATE_V2) => {
                let segment = read_u32(&mut r)?;
                let frame_index = read_u64(&mut r)?;
                let decision = GateDecision::from_u8(read_u8(&mut r)?)?;
                let mask_device_index = read_u64(&mut r)?;
                let (mask_seq, erode_px, basis) = if tag == TAG_GATE_V2 {
                    let seq = read_u64(&mut r)?;
                    let erode_px = read_u8(&mut r)?;
                    let basis = TrackBasis::from_u8(read_u8(&mut r)?)?;
                    (seq, erode_px, basis)
                } else {
                    let erode_px = read_u8(&mut r)?;
                    let seq = newest_of_frame.get(&(segment, mask_device_index)).copied().unwrap_or(NO_MASK_SEQ);
                    (seq, erode_px, TrackBasis::Legacy)
                };
                out.push(LiveMaskEvent::Gate { segment, frame_index, decision, mask_device_index, mask_seq, erode_px, basis });
            }
            other => return Err(IoError::Parse(format!("{}: unknown live_mask tag {other}", path.display()))),
        }
    }
    Ok(out)
}

fn read_u8(r: &mut impl Read) -> Result<u8, IoError> {
    let mut b = [0u8; 1];
    r.read_exact(&mut b).map_err(|e| IoError::Truncated(e.to_string()))?;
    Ok(b[0])
}

fn read_u32(r: &mut impl Read) -> Result<u32, IoError> {
    let mut b = [0u8; 4];
    r.read_exact(&mut b).map_err(|e| IoError::Truncated(e.to_string()))?;
    Ok(u32::from_le_bytes(b))
}

fn read_u64(r: &mut impl Read) -> Result<u64, IoError> {
    let mut b = [0u8; 8];
    r.read_exact(&mut b).map_err(|e| IoError::Truncated(e.to_string()))?;
    Ok(u64::from_le_bytes(b))
}

fn read_f32(r: &mut impl Read) -> Result<f32, IoError> {
    let mut b = [0u8; 4];
    r.read_exact(&mut b).map_err(|e| IoError::Truncated(e.to_string()))?;
    Ok(f32::from_le_bytes(b))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rle_roundtrip_preserves_binary_mask_and_handles_long_runs() {
        let mut data = vec![0u8; 640 * 512];
        for y in 120..360 {
            for x in 200..440 {
                data[y * 640 + x] = 255;
            }
        }
        let rle = encode_mask_rle(&data);
        assert!(rle.len() < 4096, "expected compact RLE, got {} bytes", rle.len());
        let decoded = decode_mask_rle(&rle, 640 * 512).unwrap();
        assert_eq!(decoded, data);
    }

    fn temp_file(name: &str) -> std::path::PathBuf {
        let dir = std::env::temp_dir().join(format!("scancraft_live_mask_{name}_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir.join("live_mask.bin")
    }

    fn mask(seq: u64, device_index: u64) -> LiveMaskEvent {
        LiveMaskEvent::Mask {
            segment: 0,
            seq,
            device_index,
            timestamp_ms: 200,
            tracking: true,
            iou: 0.94,
            width: 8,
            height: 4,
            mask_rle: encode_mask_rle(&[255; 32]),
        }
    }

    #[test]
    fn write_and_read_live_mask_events_roundtrips() {
        let path = temp_file("roundtrip");
        let events = vec![
            LiveMaskEvent::Prompt { segment: 0, frame_index: 3, timestamp_ms: 200, kind: PromptKind::Include, coords: [0.5, 0.45, 0.0, 0.0] },
            mask(0, 3),
            // A second mask answers the same device frame (a new click on it).
            mask(1, 3),
            LiveMaskEvent::Gate { segment: 0, frame_index: 4, decision: GateDecision::Masked, mask_device_index: 3, mask_seq: 1, erode_px: 1, basis: TrackBasis::Scene },
            LiveMaskEvent::Gate { segment: 0, frame_index: 5, decision: GateDecision::Hold, mask_device_index: 0, mask_seq: NO_MASK_SEQ, erode_px: 0, basis: TrackBasis::Object },
        ];
        write_live_masks(&path, &events).unwrap();
        assert_eq!(read_live_masks(&path).unwrap(), events);
        let _ = std::fs::remove_dir_all(path.parent().unwrap());
    }

    /// The bytes a version-1 writer produced (tags 1-3, no mask numbers, no track basis).
    fn version_1_file(path: &std::path::Path) {
        let mut b = Vec::new();
        b.extend_from_slice(LIVE_MASK_MAGIC);
        b.extend_from_slice(&1u32.to_le_bytes());
        // Prompt: segment 0, frame 3, 200 ms, Include, (0.5, 0.45, 0, 0).
        b.push(1);
        b.extend_from_slice(&0u32.to_le_bytes());
        b.extend_from_slice(&3u64.to_le_bytes());
        b.extend_from_slice(&200u64.to_le_bytes());
        b.push(1);
        for c in [0.5f32, 0.45, 0.0, 0.0] {
            b.extend_from_slice(&c.to_le_bytes());
        }
        // Two masks of the same device frame 3 (the second answers a new click), then a gate.
        for _ in 0..2 {
            let rle = encode_mask_rle(&[255; 32]);
            b.push(2);
            b.extend_from_slice(&0u32.to_le_bytes());
            b.extend_from_slice(&3u64.to_le_bytes());
            b.extend_from_slice(&200u64.to_le_bytes());
            b.push(1);
            b.extend_from_slice(&0.94f32.to_le_bytes());
            b.extend_from_slice(&8u32.to_le_bytes());
            b.extend_from_slice(&4u32.to_le_bytes());
            b.extend_from_slice(&(rle.len() as u32).to_le_bytes());
            b.extend_from_slice(&rle);
        }
        b.push(3);
        b.extend_from_slice(&0u32.to_le_bytes());
        b.extend_from_slice(&4u64.to_le_bytes());
        b.push(1);
        b.extend_from_slice(&3u64.to_le_bytes());
        b.push(2);
        std::fs::write(path, b).unwrap();
    }

    #[test]
    fn a_version_1_file_still_reads_with_numbered_masks_and_the_legacy_basis() {
        let path = temp_file("v1");
        version_1_file(&path);
        let events = read_live_masks(&path).unwrap();
        assert_eq!(events.len(), 4);
        assert!(matches!(events[1], LiveMaskEvent::Mask { seq: 0, device_index: 3, .. }));
        assert!(matches!(events[2], LiveMaskEvent::Mask { seq: 1, device_index: 3, .. }));
        // The gate names the newest mask of its device frame, and tracked on the masked depth.
        assert_eq!(
            events[3],
            LiveMaskEvent::Gate { segment: 0, frame_index: 4, decision: GateDecision::Masked, mask_device_index: 3, mask_seq: 1, erode_px: 2, basis: TrackBasis::Legacy }
        );
        let _ = std::fs::remove_dir_all(path.parent().unwrap());
    }

    #[test]
    fn a_corrupt_file_is_refused_without_allocating_what_its_lengths_claim() {
        let path = temp_file("corrupt");
        // A mask header of 4 billion by 4 billion pixels and a run length of 4 GB.
        let mut b = Vec::new();
        b.extend_from_slice(LIVE_MASK_MAGIC);
        b.extend_from_slice(&LIVE_MASK_VERSION.to_le_bytes());
        b.push(TAG_MASK_SEQ);
        b.extend_from_slice(&0u32.to_le_bytes());
        b.extend_from_slice(&0u64.to_le_bytes());
        b.extend_from_slice(&3u64.to_le_bytes());
        b.extend_from_slice(&200u64.to_le_bytes());
        b.push(1);
        b.extend_from_slice(&0.9f32.to_le_bytes());
        b.extend_from_slice(&u32::MAX.to_le_bytes());
        b.extend_from_slice(&u32::MAX.to_le_bytes());
        b.extend_from_slice(&u32::MAX.to_le_bytes());
        std::fs::write(&path, &b).unwrap();
        assert!(matches!(read_live_masks(&path), Err(IoError::Parse(_))));

        // Sides within bounds, but a run length longer than the file has left.
        let mut b2 = b[..b.len() - 12].to_vec();
        b2.extend_from_slice(&600u32.to_le_bytes());
        b2.extend_from_slice(&500u32.to_le_bytes());
        b2.extend_from_slice(&200_000u32.to_le_bytes());
        b2.extend_from_slice(&[0x7F; 16]);
        std::fs::write(&path, &b2).unwrap();
        assert!(read_live_masks(&path).is_err());

        // A truncated file and a file with an unknown tag.
        let ok = temp_file("corrupt-ok");
        write_live_masks(&ok, &[mask(0, 3)]).unwrap();
        let bytes = std::fs::read(&ok).unwrap();
        std::fs::write(&path, &bytes[..bytes.len() - 3]).unwrap();
        assert!(matches!(read_live_masks(&path), Err(IoError::Truncated(_))));
        let mut unknown = bytes.clone();
        unknown.push(99);
        std::fs::write(&path, &unknown).unwrap();
        assert!(matches!(read_live_masks(&path), Err(IoError::Parse(_))));
        let _ = std::fs::remove_dir_all(path.parent().unwrap());
        let _ = std::fs::remove_dir_all(ok.parent().unwrap());
    }

    #[test]
    fn rle_decoding_refuses_a_length_the_data_cannot_reach() {
        // Decoding must not reserve what the caller claims: 4 bytes of runs never make 1 GB.
        assert!(decode_mask_rle(&[0x81, 0x01, 0x7F, 0x7F], 1 << 30).is_err());
        assert!(decode_mask_rle(&[0x81, 0x01, 0x7F, 0x7F], 16).is_err());
        assert!(decode_mask_rle(&[0x81, 0x01, 0x7F, 0x7F], 4).is_err());
        assert!(decode_mask_rle(&[0x00], 1).is_err());
        assert_eq!(decode_mask_rle(&[0x82, 0x01], 3).unwrap(), vec![255, 255, 0]);
    }
}
