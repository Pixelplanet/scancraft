//! Optional binary recording of live AI object masks and prompts (`pass-<id>/live_mask.bin`),
//! so AI-masked sessions replay deterministically without running SAM 2.1 again and post-scan
//! AI segmentation can start from the live object selection.

use std::fs::File;
use std::io::{BufReader, BufWriter, Read, Write};
use std::path::Path;

use crate::{fsutil, IoError};

pub const LIVE_MASK_MAGIC: &[u8; 8] = b"SCLMASK\0";
pub const LIVE_MASK_VERSION: u32 = 1;

const TAG_PROMPT: u8 = 1;
const TAG_MASK: u8 = 2;
const TAG_GATE: u8 = 3;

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
        mask_device_index: u64,
        erode_px: u8,
    },
}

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
pub fn decode_mask_rle(rle: &[u8], expected_len: usize) -> Result<Vec<u8>, IoError> {
    let mut out = Vec::with_capacity(expected_len);
    for &b in rle {
        let fg = (b & 0x80) != 0;
        let run = (b & 0x7F) as usize;
        if run == 0 {
            return Err(IoError::Parse("invalid zero-length RLE run in live_mask.bin".into()));
        }
        let val = if fg { 255 } else { 0 };
        out.resize(out.len() + run, val);
        if out.len() > expected_len {
            return Err(IoError::Parse(format!(
                "live_mask RLE decoded length exceeds expected {expected_len}"
            )));
        }
    }
    if out.len() != expected_len {
        return Err(IoError::Truncated(format!(
            "live_mask RLE decoded {} bytes, expected {expected_len}",
            out.len()
        )));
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
                LiveMaskEvent::Prompt {
                    segment,
                    frame_index,
                    timestamp_ms,
                    kind,
                    coords,
                } => {
                    bw.write_all(&[TAG_PROMPT])?;
                    bw.write_all(&segment.to_le_bytes())?;
                    bw.write_all(&frame_index.to_le_bytes())?;
                    bw.write_all(&timestamp_ms.to_le_bytes())?;
                    bw.write_all(&[*kind as u8])?;
                    for c in coords {
                        bw.write_all(&c.to_le_bytes())?;
                    }
                }
                LiveMaskEvent::Mask {
                    segment,
                    device_index,
                    timestamp_ms,
                    tracking,
                    iou,
                    width,
                    height,
                    mask_rle,
                } => {
                    bw.write_all(&[TAG_MASK])?;
                    bw.write_all(&segment.to_le_bytes())?;
                    bw.write_all(&device_index.to_le_bytes())?;
                    bw.write_all(&timestamp_ms.to_le_bytes())?;
                    bw.write_all(&[u8::from(*tracking)])?;
                    bw.write_all(&iou.to_le_bytes())?;
                    bw.write_all(&width.to_le_bytes())?;
                    bw.write_all(&height.to_le_bytes())?;
                    bw.write_all(&(mask_rle.len() as u32).to_le_bytes())?;
                    bw.write_all(mask_rle)?;
                }
                LiveMaskEvent::Gate {
                    segment,
                    frame_index,
                    decision,
                    mask_device_index,
                    erode_px,
                } => {
                    bw.write_all(&[TAG_GATE])?;
                    bw.write_all(&segment.to_le_bytes())?;
                    bw.write_all(&frame_index.to_le_bytes())?;
                    bw.write_all(&[*decision as u8])?;
                    bw.write_all(&mask_device_index.to_le_bytes())?;
                    bw.write_all(&[*erode_px])?;
                }
            }
        }
        bw.flush()?;
        Ok(())
    })
}

pub fn read_live_masks(path: &Path) -> Result<Vec<LiveMaskEvent>, IoError> {
    let f = File::open(path)?;
    let mut r = BufReader::new(f);
    let mut magic = [0u8; 8];
    r.read_exact(&mut magic)?;
    if &magic != LIVE_MASK_MAGIC {
        return Err(IoError::Parse(format!("{}: invalid live_mask.bin magic", path.display())));
    }
    let version = read_u32(&mut r)?;
    if version != LIVE_MASK_VERSION {
        return Err(IoError::Unsupported(format!(
            "{}: unsupported live_mask.bin version {version}",
            path.display()
        )));
    }
    let mut out = Vec::new();
    loop {
        let mut tag = [0u8; 1];
        match r.read(&mut tag)? {
            0 => break,
            _ => match tag[0] {
                TAG_PROMPT => {
                    let segment = read_u32(&mut r)?;
                    let frame_index = read_u64(&mut r)?;
                    let timestamp_ms = read_u64(&mut r)?;
                    let kind = PromptKind::from_u8(read_u8(&mut r)?)?;
                    let coords = [read_f32(&mut r)?, read_f32(&mut r)?, read_f32(&mut r)?, read_f32(&mut r)?];
                    out.push(LiveMaskEvent::Prompt {
                        segment,
                        frame_index,
                        timestamp_ms,
                        kind,
                        coords,
                    });
                }
                TAG_MASK => {
                    let segment = read_u32(&mut r)?;
                    let device_index = read_u64(&mut r)?;
                    let timestamp_ms = read_u64(&mut r)?;
                    let tracking = read_u8(&mut r)? != 0;
                    let iou = read_f32(&mut r)?;
                    let width = read_u32(&mut r)?;
                    let height = read_u32(&mut r)?;
                    let rle_len = read_u32(&mut r)? as usize;
                    let max_rle = (width as usize).saturating_mul(height as usize).saturating_add(4);
                    if rle_len > max_rle {
                        return Err(IoError::Parse(format!("live_mask record length {rle_len} exceeds image bounds")));
                    }
                    let mut mask_rle = vec![0u8; rle_len];
                    r.read_exact(&mut mask_rle)?;
                    out.push(LiveMaskEvent::Mask {
                        segment,
                        device_index,
                        timestamp_ms,
                        tracking,
                        iou,
                        width,
                        height,
                        mask_rle,
                    });
                }
                TAG_GATE => {
                    let segment = read_u32(&mut r)?;
                    let frame_index = read_u64(&mut r)?;
                    let decision = GateDecision::from_u8(read_u8(&mut r)?)?;
                    let mask_device_index = read_u64(&mut r)?;
                    let erode_px = read_u8(&mut r)?;
                    out.push(LiveMaskEvent::Gate {
                        segment,
                        frame_index,
                        decision,
                        mask_device_index,
                        erode_px,
                    });
                }
                other => return Err(IoError::Parse(format!("{}: unknown live_mask tag {other}", path.display()))),
            },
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

    #[test]
    fn write_and_read_live_mask_events_roundtrips() {
        let dir = std::env::temp_dir().join(format!("scancraft_live_mask_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let path = dir.join("live_mask.bin");
        let events = vec![
            LiveMaskEvent::Prompt {
                segment: 0,
                frame_index: 3,
                timestamp_ms: 200,
                kind: PromptKind::Include,
                coords: [0.5, 0.45, 0.0, 0.0],
            },
            LiveMaskEvent::Mask {
                segment: 0,
                device_index: 3,
                timestamp_ms: 200,
                tracking: true,
                iou: 0.94,
                width: 8,
                height: 4,
                mask_rle: encode_mask_rle(&vec![255; 32]),
            },
            LiveMaskEvent::Gate {
                segment: 0,
                frame_index: 4,
                decision: GateDecision::Masked,
                mask_device_index: 3,
                erode_px: 1,
            },
        ];
        write_live_masks(&path, &events).unwrap();
        let read_back = read_live_masks(&path).unwrap();
        assert_eq!(read_back, events);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
