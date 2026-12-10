//! The container of a compressed raw recording (`docs/architecture/scan-sessions.md` section 8).
//!
//! A recording file is one of two things:
//!
//! * **Legacy**: the driver's wire records back to back, no header (every recording before
//!   2026-12-10, and a file that was started in this form and is continued).
//! * **Chunked**: the 8-byte [`MAGIC`] followed by chunks. One chunk holds one pushed record:
//!
//!   ```text
//!   u8  codec        0 = stored (payload is the record), 1 = zstd
//!   u8  flags        0 (reserved)
//!   u32 payload_len  bytes that follow (little endian)
//!   u32 record_len   the record's length once decoded (little endian)
//!   ..  payload
//!   ```
//!
//! A record is stored compressed only when that is smaller than the record itself, so records
//! that are compressed already (Wi-Fi QuickLZ packets, MJPG) cost 10 bytes and no time on the
//! reading side.
//!
//! [`RecordReader`] reads both forms as the plain byte stream the drivers' parsers expect. A
//! chunked file whose last chunk was cut off (a crash) reads up to the last whole chunk.

use std::io::{self, Read};

/// First bytes of a chunked file. The first byte is not ASCII, so no wire stream (the POP 4's
/// starts `44 33 22 11`) can be taken for it; the last one is the container version.
pub const MAGIC: [u8; 8] = [0x8E, b'S', b'C', b'R', b'A', b'W', b'Z', 1];
/// The version-independent start of [`MAGIC`].
const MAGIC_PREFIX: [u8; 7] = [0x8E, b'S', b'C', b'R', b'A', b'W', b'Z'];

/// Bytes before the payload of a chunk.
pub const CHUNK_HEADER: usize = 10;
/// The zstd level used: 1 is the fastest that still entropy-codes (see the measurements in the
/// docs); `-1` and `3` were no better on laser frames.
pub const ZSTD_LEVEL: i32 = 1;
/// No record is larger than this (a corrupt length is reported instead of allocated).
pub const MAX_RECORD: usize = 1 << 30;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Codec {
    Stored = 0,
    Zstd = 1,
}

/// One record as it goes into the file.
#[derive(Debug)]
pub struct Encoded {
    pub codec: Codec,
    /// Payload of the chunk (for [`Codec::Stored`] the record itself).
    pub payload: Vec<u8>,
    pub record_len: usize,
}

/// Encodes `record`: compressed when that saves space, else stored. `ctx` is the caller's
/// compressor, created on first use and kept between calls.
pub fn encode(record: Vec<u8>, compress: bool, ctx: &mut Option<zstd::bulk::Compressor<'static>>) -> Encoded {
    let record_len = record.len();
    if compress && record_len >= 64 {
        if ctx.is_none() {
            *ctx = zstd::bulk::Compressor::new(ZSTD_LEVEL).ok();
        }
        if let Some(c) = ctx.as_mut() {
            // Only a result smaller than the record is worth keeping: ask for at most that.
            let mut out = Vec::with_capacity(record_len);
            if c.compress_to_buffer(&record, &mut out).is_ok() && out.len() < record_len {
                return Encoded { codec: Codec::Zstd, payload: out, record_len };
            }
        }
    }
    Encoded { codec: Codec::Stored, payload: record, record_len }
}

impl Encoded {
    /// The 10 header bytes of the chunk.
    pub fn header(&self) -> [u8; CHUNK_HEADER] {
        let mut h = [0u8; CHUNK_HEADER];
        h[0] = self.codec as u8;
        h[2..6].copy_from_slice(&(self.payload.len() as u32).to_le_bytes());
        h[6..10].copy_from_slice(&(self.record_len as u32).to_le_bytes());
        h
    }
    /// Bytes this chunk takes in the file.
    pub fn file_len(&self) -> u64 {
        (CHUNK_HEADER + self.payload.len()) as u64
    }
}

/// Whether `head` (the first bytes of a file) starts a chunked recording; an error for a newer
/// container version than this program reads.
pub fn is_chunked(head: &[u8]) -> io::Result<bool> {
    if head.len() >= MAGIC.len() && head[..MAGIC.len()] == MAGIC {
        return Ok(true);
    }
    if head.len() >= MAGIC.len() && head[..MAGIC_PREFIX.len()] == MAGIC_PREFIX {
        return Err(io::Error::new(io::ErrorKind::InvalidData, format!("raw recording container version {} is newer than this program reads ({})", head[7], MAGIC[7])));
    }
    Ok(false)
}

/// Where the last whole chunk of a chunked file ends: the length to keep after a crash cut a
/// chunk. `file` is read from its start (the header included); `len` is its size.
pub fn valid_length<F: Read + io::Seek>(file: &mut F, len: u64) -> io::Result<u64> {
    let mut at = MAGIC.len() as u64;
    let mut head = [0u8; CHUNK_HEADER];
    while at + CHUNK_HEADER as u64 <= len {
        file.seek(io::SeekFrom::Start(at))?;
        file.read_exact(&mut head)?;
        let (_, payload, _) = parse_header(&head)?;
        let end = at + (CHUNK_HEADER + payload) as u64;
        if end > len {
            break;
        }
        at = end;
    }
    Ok(at)
}

/// (codec, payload length, record length) of a chunk header.
fn parse_header(h: &[u8; CHUNK_HEADER]) -> io::Result<(Codec, usize, usize)> {
    let codec = match h[0] {
        0 => Codec::Stored,
        1 => Codec::Zstd,
        c => return Err(io::Error::new(io::ErrorKind::InvalidData, format!("raw recording chunk with unknown codec {c}"))),
    };
    let payload = u32::from_le_bytes([h[2], h[3], h[4], h[5]]) as usize;
    let record = u32::from_le_bytes([h[6], h[7], h[8], h[9]]) as usize;
    if h[1] != 0 || payload > MAX_RECORD || record > MAX_RECORD || (codec == Codec::Stored && payload != record) {
        return Err(io::Error::new(io::ErrorKind::InvalidData, "raw recording chunk header is damaged"));
    }
    Ok((codec, payload, record))
}

enum Mode {
    /// Bytes of an unchunked stream: the sniffed `prefix` first, then the inner reader.
    Plain { prefix: Vec<u8>, at: usize },
    /// Chunks: `buf[at..]` is the rest of the current record.
    Chunked { buf: Vec<u8>, at: usize, payload: Vec<u8>, decoder: Option<zstd::bulk::Decompressor<'static>> },
}

/// Reads a raw recording as the plain byte stream of the driver's records, whichever form it is
/// in (see the module docs).
pub struct RecordReader<R: Read> {
    inner: R,
    mode: Mode,
}

impl<R: Read> RecordReader<R> {
    /// Looks at the start of `inner`: a chunked file's header is consumed, anything else is
    /// passed through unchanged (its first bytes are kept).
    pub fn new(mut inner: R) -> io::Result<Self> {
        let mut head = [0u8; 8];
        let mut n = 0;
        while n < head.len() {
            match inner.read(&mut head[n..]) {
                Ok(0) => break,
                Ok(k) => n += k,
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => return Err(e),
            }
        }
        if is_chunked(&head[..n])? {
            return Ok(Self::chunked(inner));
        }
        Ok(Self { inner, mode: Mode::Plain { prefix: head[..n].to_vec(), at: 0 } })
    }

    /// `inner` starts at a chunk (no file header): the part of a chunked file one capture
    /// session wrote.
    pub fn chunked(inner: R) -> Self {
        Self { inner, mode: Mode::Chunked { buf: Vec::new(), at: 0, payload: Vec::new(), decoder: None } }
    }
}

/// Reads exactly `buf.len()` bytes, or reports how many were there when the stream ended.
fn read_up_to<R: Read>(r: &mut R, buf: &mut [u8]) -> io::Result<usize> {
    let mut n = 0;
    while n < buf.len() {
        match r.read(&mut buf[n..]) {
            Ok(0) => break,
            Ok(k) => n += k,
            Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
            Err(e) => return Err(e),
        }
    }
    Ok(n)
}

impl<R: Read> Read for RecordReader<R> {
    fn read(&mut self, out: &mut [u8]) -> io::Result<usize> {
        if out.is_empty() {
            return Ok(0);
        }
        match &mut self.mode {
            Mode::Plain { prefix, at } => {
                if *at < prefix.len() {
                    let n = out.len().min(prefix.len() - *at);
                    out[..n].copy_from_slice(&prefix[*at..*at + n]);
                    *at += n;
                    return Ok(n);
                }
                self.inner.read(out)
            }
            Mode::Chunked { buf, at, payload, decoder } => {
                while *at >= buf.len() {
                    let mut head = [0u8; CHUNK_HEADER];
                    let got = read_up_to(&mut self.inner, &mut head)?;
                    if got < CHUNK_HEADER {
                        if got > 0 {
                            log::warn!("raw recording ends inside a chunk header ({got} of {CHUNK_HEADER} bytes): the recording was cut off");
                        }
                        return Ok(0);
                    }
                    let (codec, payload_len, record_len) = parse_header(&head)?;
                    // Grown as the bytes arrive, so a damaged length cannot allocate a gigabyte.
                    payload.clear();
                    (&mut self.inner).take(payload_len as u64).read_to_end(payload)?;
                    if payload.len() < payload_len {
                        log::warn!("raw recording ends inside a chunk ({payload_len} bytes expected): the recording was cut off");
                        return Ok(0);
                    }
                    match codec {
                        Codec::Stored => std::mem::swap(buf, payload),
                        Codec::Zstd => {
                            if decoder.is_none() {
                                *decoder = Some(zstd::bulk::Decompressor::new()?);
                            }
                            buf.clear();
                            buf.reserve(record_len);
                            let n = decoder.as_mut().expect("set above").decompress_to_buffer(payload.as_slice(), buf)?;
                            if n != record_len {
                                return Err(io::Error::new(io::ErrorKind::InvalidData, format!("raw recording chunk decodes to {n} bytes, its header says {record_len}")));
                            }
                        }
                    }
                    *at = 0;
                }
                let n = out.len().min(buf.len() - *at);
                out[..n].copy_from_slice(&buf[*at..*at + n]);
                *at += n;
                Ok(n)
            }
        }
    }
}

/// `bytes` of a recording (either form) as the plain stream: borrowed when it is not chunked.
pub fn unpack(bytes: &[u8]) -> io::Result<std::borrow::Cow<'_, [u8]>> {
    if !is_chunked(bytes)? {
        return Ok(std::borrow::Cow::Borrowed(bytes));
    }
    let mut out = Vec::new();
    RecordReader::new(bytes)?.read_to_end(&mut out)?;
    Ok(std::borrow::Cow::Owned(out))
}
