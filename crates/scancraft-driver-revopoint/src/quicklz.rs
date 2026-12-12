//! Decoder for QuickLZ 1.5.0 level-1 blocks, the compression of the POP 4's Wi-Fi media packets
//! (`docs/protocol/framing.md` §5).
//!
//! Derived from the quicklz crate 0.3.1 (<https://github.com/ReSpeak/quicklz>, tag v0.3.1, commit
//! d905415), "Copyright (c) 2015 Sebastian Neubauer" (its LICENSE-MIT), used under the MIT
//! licence: its level-1 `decompress` (control word, `next_hashed`, `update_hashtable`,
//! `copy_buffer_bytes`, the plain tail) and its format description `Format.md` (same commit).
//! Changes: works on slices (into the caller's buffer, with a reusable hash table), can stop
//! after a prefix, accepts stored blocks whatever their level bits say, refuses blocks made with
//! a streaming buffer, copies runs of literals and non-overlapping matches in one go, and returns
//! an error instead of panicking on any corrupt or truncated input.
//!
//! Block layout: a flags byte (bit 0: compressed, bit 1: 9-byte header, bits 2-3: level, bits
//! 4-5: streaming buffer, 0 = every block stands alone and the only setting decoded here), then
//! the compressed size (header included) and the decompressed size, one byte each in the 3-byte
//! header and u32 LE each in the 9-byte one. A stored block holds the data as is. A compressed
//! level-1 block is a sequence of items, each announced by one bit of a u32 LE control word read
//! before the items it covers (lowest bit first; the highest set bit is a sentinel): 0 = one
//! literal byte, 1 = a reference `[hash | len, hash]` (len 1..15 means len + 2 bytes; len 0 is
//! followed by a length byte) that copies from the last output position whose next three bytes
//! had that hash. Positions are hashed lazily: up to two bytes behind the output after a literal,
//! up to the start of a reference after it, never inside a reference. The last 10 bytes of a
//! block are always literals: once at least `dec_size - 10` bytes are out, a literal bit starts
//! the plain tail (the remaining bytes follow, with a control word in between skipped).

/// Number of entries of the level-1 hash table (12-bit hashes).
const HASHTABLE_SIZE: usize = 4096;
/// The last bytes of a compressed block are always stored as literals.
const TAIL_LITERALS: usize = 10;

const TRUNCATED: &str = "QuickLZ block is truncated";

/// Reusable QuickLZ level-1 decoder state (the hash table, so repeated calls do not allocate).
pub struct QuickLzDecompressor {
    hashtable: Box<[u32; HASHTABLE_SIZE]>,
}

impl Default for QuickLzDecompressor {
    fn default() -> Self {
        Self::new()
    }
}

/// What the header of a block says.
struct Block<'a> {
    /// Compressed (level 1) or stored.
    compressed: bool,
    /// The bytes after the header, up to the compressed size.
    body: &'a [u8],
    /// Decompressed size.
    dec_size: usize,
}

impl<'a> Block<'a> {
    fn parse(src: &'a [u8]) -> Result<Self, &'static str> {
        let flags = *src.first().ok_or("empty QuickLZ block")?;
        let (header_len, c_len, dec_size) = if flags & 2 == 2 {
            let h = src.get(..9).ok_or(TRUNCATED)?;
            let c = u32::from_le_bytes([h[1], h[2], h[3], h[4]]) as usize;
            let d = u32::from_le_bytes([h[5], h[6], h[7], h[8]]) as usize;
            (9, c, d)
        } else {
            let h = src.get(..3).ok_or(TRUNCATED)?;
            (3, h[1] as usize, h[2] as usize)
        };
        if c_len < header_len {
            return Err("QuickLZ compressed size is smaller than its header");
        }
        let body = src.get(header_len..c_len).ok_or(TRUNCATED)?;
        let compressed = flags & 1 == 1;
        if !compressed {
            // Stored: any level bits are accepted (the USB recorder writes flags 0x02).
            if body.len() != dec_size {
                return Err("QuickLZ stored block: sizes do not match");
            }
        } else if (flags >> 2) & 0b11 != 1 {
            return Err("unsupported QuickLZ level (only level 1 is decoded)");
        } else if (flags >> 4) & 0b11 != 0 {
            // Made with a streaming buffer: refers back to earlier blocks.
            return Err("QuickLZ streaming blocks are not supported");
        }
        Ok(Self { compressed, body, dec_size })
    }
}

impl QuickLzDecompressor {
    pub fn new() -> Self {
        Self { hashtable: Box::new([0; HASHTABLE_SIZE]) }
    }

    /// Decompresses a whole block into `dst` and returns its decompressed length. Error if `dst`
    /// is shorter than that, or if the block is corrupt, truncated or not level 1.
    pub fn decompress(&mut self, src: &[u8], dst: &mut [u8]) -> Result<usize, &'static str> {
        let block = Block::parse(src)?;
        let out = dst.get_mut(..block.dec_size).ok_or("output buffer too small for the QuickLZ block")?;
        if !block.compressed {
            out.copy_from_slice(block.body);
            return Ok(block.dec_size);
        }
        decompress_level1(&mut self.hashtable, block.body, out, block.dec_size)
    }

    /// The first `min(want, dec_size)` bytes of the block, decoding only as far as needed: exactly
    /// the start of what [`Self::decompress`] gives (used to read a packet's in-band header).
    pub fn decompress_prefix(&mut self, src: &[u8], want: usize) -> Result<Vec<u8>, &'static str> {
        let block = Block::parse(src)?;
        let n = want.min(block.dec_size);
        if !block.compressed {
            return Ok(block.body[..n].to_vec());
        }
        let mut out = vec![0u8; n];
        decompress_level1(&mut self.hashtable, block.body, &mut out, block.dec_size)?;
        Ok(out)
    }
}

/// One-shot level-1 (or stored) decompression into `dst`; see [`QuickLzDecompressor::decompress`].
pub fn decompress_quicklz_level1(src: &[u8], dst: &mut [u8]) -> Result<usize, &'static str> {
    QuickLzDecompressor::new().decompress(src, dst)
}

fn hash(val: u32) -> usize {
    (((val >> 12) ^ val) & 0xfff) as usize
}

fn read_u24(inp: &[u8]) -> u32 {
    u32::from(inp[0]) | u32::from(inp[1]) << 8 | u32::from(inp[2]) << 16
}

/// Updates the hashtable for the positions `[start, end)` of `dest`; each needs its three bytes,
/// so `end + 2 <= dest.len()`.
#[inline]
fn update_hashtable(hashtable: &mut [u32; HASHTABLE_SIZE], dest: &[u8], start: usize, end: usize) {
    if start >= end {
        return;
    }
    for (i, window) in dest[start..end + 2].windows(3).enumerate() {
        hashtable[hash(read_u24(window))] = (start + i) as u32;
    }
}

/// Copies `[start, start + length)` of `buf` to `pos` (`start < pos`); the ranges may overlap,
/// then every byte is read after it was written (a repeating pattern).
#[inline]
fn copy_buffer_bytes(buf: &mut [u8], start: usize, pos: usize, length: usize) {
    let distance = pos - start;
    if distance >= length {
        buf.copy_within(start..start + length, pos);
        return;
    }
    // Overlapping: copy whole periods of the pattern, each one doubling what is there.
    let mut done = 0;
    let mut period = distance;
    while done < length {
        let n = period.min(length - done);
        buf.copy_within(start..start + n, pos + done);
        done += n;
        period += n;
    }
}

/// The compressed bytes, read front to back.
struct Input<'a> {
    data: &'a [u8],
    pos: usize,
}

impl Input<'_> {
    #[inline]
    fn read_u8(&mut self) -> Result<u8, &'static str> {
        let b = *self.data.get(self.pos).ok_or(TRUNCATED)?;
        self.pos += 1;
        Ok(b)
    }

    #[inline]
    fn read_u32(&mut self) -> Result<u32, &'static str> {
        let b = self.data.get(self.pos..self.pos + 4).ok_or(TRUNCATED)?;
        self.pos += 4;
        Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }

    #[inline]
    fn read_slice(&mut self, n: usize) -> Result<&[u8], &'static str> {
        let s = self.data.get(self.pos..self.pos + n).ok_or(TRUNCATED)?;
        self.pos += n;
        Ok(s)
    }
}

/// Decodes the level-1 `body` of a block of `dec_size` bytes into `dest`
/// (`dest.len() <= dec_size`); stops once `dest` is full. Returns the bytes written.
fn decompress_level1(
    hashtable: &mut [u32; HASHTABLE_SIZE],
    body: &[u8],
    dest: &mut [u8],
    dec_size: usize,
) -> Result<usize, &'static str> {
    debug_assert!(dest.len() <= dec_size);
    let limit = dest.len();
    let tail_start = dec_size.saturating_sub(TAIL_LITERALS);
    hashtable.fill(0);
    let mut r = Input { data: body, pos: 0 };
    let mut control: u32 = 1;
    let mut next_hashed = 0usize;
    let mut pos = 0usize;
    loop {
        if pos >= limit && limit < dec_size {
            // A prefix is complete.
            return Ok(limit);
        }
        if control == 1 {
            control = r.read_u32()?;
        }
        if control & 1 == 1 {
            // Found a reference
            control >>= 1;
            let next = r.read_u8()?;
            let hash = usize::from(next >> 4) | usize::from(r.read_u8()?) << 4;
            let matchlen = if next & 0xf != 0 { usize::from(next & 0xf) + 2 } else { usize::from(r.read_u8()?) };
            if matchlen < 3 {
                return Err("QuickLZ reference too short");
            }
            if pos + matchlen > dec_size {
                return Err("QuickLZ reference runs past the end of the block");
            }
            let offset = hashtable[hash] as usize;
            if offset >= pos {
                return Err("QuickLZ reference to data not yet decoded");
            }
            if pos + matchlen > limit {
                // The prefix ends inside this reference.
                copy_buffer_bytes(dest, offset, pos, limit - pos);
                return Ok(limit);
            }
            copy_buffer_bytes(dest, offset, pos, matchlen);
            // Hash up to the reference's start (its three bytes are out now).
            update_hashtable(hashtable, dest, next_hashed, pos + 1);
            pos += matchlen;
            next_hashed = pos;
        } else if pos >= tail_start {
            // The plain tail: the remaining bytes are literals (a control word in between is
            // skipped).
            while pos < limit {
                if control == 1 {
                    r.read_u32()?;
                }
                control >>= 1;
                dest[pos] = r.read_u8()?;
                pos += 1;
            }
            return Ok(pos);
        } else {
            // A run of literals: the control bits up to the next reference bit (or the sentinel),
            // not into the tail.
            let run = (control.trailing_zeros() as usize).min(tail_start - pos).min(limit - pos);
            let lits = r.read_slice(run)?;
            dest[pos..pos + run].copy_from_slice(lits);
            pos += run;
            // A (corrupt) control word of 0 marks everything as literals.
            control = control.checked_shr(run as u32).unwrap_or(0);
            let end = pos.saturating_sub(2);
            update_hashtable(hashtable, dest, next_hashed, end);
            next_hashed = next_hashed.max(end);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_stored_block_decodes() {
        let mut decompressor = QuickLzDecompressor::new();
        let raw_payload = b"Hello Revopoint POP 4 Depth Data!";
        let mut comp = vec![0u8; 9 + raw_payload.len()];
        comp[0] = 0x02; // Flags: stored, 9-byte header
        let c_len = (9 + raw_payload.len()) as u32;
        let dec_size = raw_payload.len() as u32;
        comp[1..5].copy_from_slice(&c_len.to_le_bytes());
        comp[5..9].copy_from_slice(&dec_size.to_le_bytes());
        comp[9..].copy_from_slice(raw_payload);

        let mut out = vec![0u8; 128];
        let bytes = decompressor.decompress(&comp, &mut out).expect("decompresses");
        assert_eq!(&out[..bytes], raw_payload);
    }

    /// The last 10 bytes of a block are always literals, but a reference that starts before them
    /// may end inside them: the plain tail starts at the first literal bit once `dec_size - 10`
    /// bytes are out. An earlier decoder switched to the tail once `dec_size - 14` bytes were out
    /// (4 bytes too soon), so a reference that started in the last 14 bytes after a literal was
    /// read as tail literals and the frame failed with "End of stream in end-literals" (about a
    /// third of the 6 B/px marker frames on 2026-11-01).
    #[test]
    fn decodes_matches_close_to_the_end() {
        let mut seed = 1u32;
        for len in (300..1500).step_by(7) {
            let data: Vec<u8> = (0..len)
                .map(|i| {
                    seed = seed.wrapping_mul(1103515245).wrapping_add(12345);
                    if i % 64 < 40 { (i % 9) as u8 } else { (seed >> 24) as u8 }
                })
                .collect();
            let comp = ::quicklz::compress(&data, ::quicklz::CompressionLevel::Lvl1);
            let mut out = vec![0u8; len];
            let n = decompress_quicklz_level1(&comp, &mut out).unwrap_or_else(|e| panic!("len {len}: {e}"));
            assert_eq!(&out[..n], &data[..], "len {len}");
        }
    }

    /// The prefix decoder gives exactly the start of the full result, for compressed blocks of
    /// any length (also shorter than the prefix) and for stored ones.
    #[test]
    fn a_prefix_is_the_start_of_the_whole() {
        let mut seed = 7u32;
        for len in [5usize, 60, 128, 139, 200, 700, 5000, 70_000] {
            let data: Vec<u8> = (0..len)
                .map(|i| {
                    seed = seed.wrapping_mul(1103515245).wrapping_add(12345);
                    if i % 50 < 30 { (i % 7) as u8 } else { (seed >> 24) as u8 }
                })
                .collect();
            let comp = ::quicklz::compress(&data, ::quicklz::CompressionLevel::Lvl1);
            let mut dec = QuickLzDecompressor::new();
            for want in [0usize, 1, 76, 128, 4096] {
                let got = dec.decompress_prefix(&comp, want).unwrap_or_else(|e| panic!("len {len} want {want}: {e}"));
                assert_eq!(got, &data[..want.min(len)], "len {len} want {want}");
            }
            // The full decoder still works after prefix runs on the same instance.
            let mut out = vec![0u8; len];
            assert_eq!(dec.decompress(&comp, &mut out), Ok(len));
            assert_eq!(out, data);
        }
        let mut stored = vec![0x02];
        stored.extend_from_slice(&(9u32 + 300).to_le_bytes());
        stored.extend_from_slice(&300u32.to_le_bytes());
        stored.extend((0..300).map(|i| i as u8));
        assert_eq!(QuickLzDecompressor::new().decompress_prefix(&stored, 128).unwrap(), (0..128).map(|i| i as u8).collect::<Vec<_>>());
    }

    /// The two recorded POP 4 depth packets (made by the scanner's own encoder, not the crate's):
    /// decoded exactly as the quicklz crate decodes them, and pinned by SHA-256 (the replaced
    /// decoder, this one and the crate all gave these bytes on 2026-12-12).
    #[test]
    fn decodes_the_recorded_depth_frames() {
        use sha2::{Digest, Sha256};
        for (name, sha) in [
            ("pop4_depth_frame.bin", "84ce009bde09a6a87a230b6bc2fac89608fdacb7f87f1b2a3621a8510808abd0"),
            ("live_pop4_frame.bin", "1ad25989bff5a6cc14661fb4d8a4cdc4ff0aabeeca897161682a798bf85f28e5"),
        ] {
            let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures").join(name);
            let compressed = std::fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
            assert_eq!(compressed[0], 0x47, "{name}: compressed, 9-byte header, level 1, no streaming buffer");
            let mut out = vec![0u8; 655_360];
            let n = decompress_quicklz_level1(&compressed, &mut out).unwrap_or_else(|e| panic!("{name}: {e}"));
            assert_eq!(n, 655_360, "{name}: 640 x 512 x 2 bytes");
            let reference = ::quicklz::decompress(&mut std::io::Cursor::new(&compressed), u32::MAX).expect("crate decodes");
            assert!(out == reference, "{name}: differs from the quicklz crate");
            let digest: String = Sha256::digest(&out).iter().map(|b| format!("{b:02x}")).collect();
            assert_eq!(digest, sha, "{name}");
            let mut dec = QuickLzDecompressor::new();
            for want in [76, 128] {
                assert_eq!(dec.decompress_prefix(&compressed, want).unwrap(), &out[..want], "{name} prefix {want}");
            }
        }
    }

    /// A small deterministic generator for the test inputs.
    struct Lcg(u64);

    impl Lcg {
        fn next(&mut self) -> u32 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (self.0 >> 33) as u32
        }
    }

    /// Inputs of one length in several flavours: random, runs, short periods, mixed text-like
    /// and depth-like (slowly changing u16 with zero areas).
    fn inputs(len: usize, rng: &mut Lcg) -> Vec<Vec<u8>> {
        let random: Vec<u8> = (0..len).map(|_| rng.next() as u8).collect();
        let runs: Vec<u8> = {
            let mut v = Vec::with_capacity(len);
            while v.len() < len {
                let b = rng.next() as u8;
                let n = 1 + rng.next() as usize % 40;
                v.extend(std::iter::repeat(b).take(n.min(len - v.len())));
            }
            v
        };
        let period = 1 + rng.next() as usize % 7;
        let periodic: Vec<u8> = (0..len).map(|i| (i % period) as u8 * 31).collect();
        let words: &[&[u8]] = &[b"depth ", b"frame ", b"POP 4 ", b"scan", b"\n", b"0000", b"marker "];
        let mixed: Vec<u8> = {
            let mut v = Vec::with_capacity(len);
            while v.len() < len {
                if rng.next() % 4 == 0 {
                    v.push(rng.next() as u8);
                } else {
                    v.extend_from_slice(words[rng.next() as usize % words.len()]);
                }
            }
            v.truncate(len);
            v
        };
        let depth: Vec<u8> = {
            let mut v = Vec::with_capacity(len);
            let mut z = 4000u16;
            while v.len() < len {
                z = if rng.next() % 50 == 0 { 0 } else { z.wrapping_add((rng.next() % 5) as u16).wrapping_sub(2) };
                v.extend_from_slice(&z.to_le_bytes());
            }
            v.truncate(len);
            v
        };
        vec![random, runs, periodic, mixed, depth]
    }

    /// Our decoder against the quicklz crate on blocks it made, and against the original data.
    fn check_against_crate(data: &[u8], dec: &mut QuickLzDecompressor) {
        let comp = ::quicklz::compress(data, ::quicklz::CompressionLevel::Lvl1);
        let reference = ::quicklz::decompress(&mut std::io::Cursor::new(&comp), u32::MAX).expect("crate decodes");
        assert_eq!(reference, data);
        let mut out = vec![0xa5u8; data.len() + 3];
        let n = dec.decompress(&comp, &mut out).unwrap_or_else(|e| panic!("len {}: {e}", data.len()));
        assert_eq!(n, data.len());
        assert_eq!(&out[..n], &reference[..], "len {}", data.len());
        assert!(out[n..].iter().all(|&b| b == 0xa5), "wrote past the block");
        for want in [0usize, 1, 3, 76, 128, data.len() / 2, data.len()] {
            let got = dec.decompress_prefix(&comp, want).unwrap_or_else(|e| panic!("len {} want {want}: {e}", data.len()));
            assert_eq!(got, &reference[..want.min(data.len())], "len {} want {want}", data.len());
        }
        if !data.is_empty() {
            let mut short = vec![0u8; data.len() - 1];
            assert!(dec.decompress(&comp, &mut short).is_err(), "output buffer too small must be an error");
        }
    }

    #[test]
    fn matches_the_quicklz_crate_on_many_inputs() {
        let mut rng = Lcg(42);
        let mut dec = QuickLzDecompressor::new();
        for len in (0..2000).chain([4095, 4096, 4097, 65_535, 65_536, 65_537]) {
            for data in inputs(len, &mut rng) {
                check_against_crate(&data, &mut dec);
            }
        }
        for data in inputs(700 * 1024, &mut rng) {
            check_against_crate(&data, &mut dec);
        }
    }

    /// The USB recorder stores raw frames as blocks with flags 0x02 (stored, 9-byte header, level
    /// bits 0), which the quicklz crate refuses; they must decode.
    #[test]
    fn a_stored_block_with_flags_0x02_decodes() {
        let data: Vec<u8> = (0..1000u32).map(|i| (i * 7) as u8).collect();
        let mut block = vec![0x02];
        block.extend_from_slice(&(9 + data.len() as u32).to_le_bytes());
        block.extend_from_slice(&(data.len() as u32).to_le_bytes());
        block.extend_from_slice(&data);
        assert!(::quicklz::decompress(&mut std::io::Cursor::new(&block), u32::MAX).is_err());
        let mut out = vec![0u8; data.len()];
        assert_eq!(decompress_quicklz_level1(&block, &mut out), Ok(data.len()));
        assert_eq!(out, data);
        assert_eq!(QuickLzDecompressor::new().decompress_prefix(&block, 76).unwrap(), &data[..76]);
        // The 3-byte header form with no level bits as well.
        let small = [0x00, 3 + 4, 4, 1, 2, 3, 4];
        let mut out = [0u8; 4];
        assert_eq!(decompress_quicklz_level1(&small, &mut out), Ok(4));
        assert_eq!(out, [1, 2, 3, 4]);
        // Sizes that disagree are an error.
        let mut bad = block.clone();
        bad[5] = bad[5].wrapping_add(1);
        assert!(decompress_quicklz_level1(&bad, &mut vec![0u8; 2000]).is_err());
    }

    #[test]
    fn a_compressed_level_3_block_is_refused() {
        let data: Vec<u8> = (0..5000u32).map(|i| (i % 13) as u8).collect();
        let block = ::quicklz::compress(&data, ::quicklz::CompressionLevel::Lvl3);
        assert_eq!(block[0] & 1, 1, "the test block must be compressed");
        assert_eq!((block[0] >> 2) & 3, 3);
        let mut out = vec![0u8; data.len()];
        assert!(decompress_quicklz_level1(&block, &mut out).is_err());
        assert!(QuickLzDecompressor::new().decompress_prefix(&block, 76).is_err());
    }

    /// Every truncation of a compressed block, with the header's size left as it was or set to
    /// the cut, is an error or a correct result, never a panic. Run the quicklz tests also
    /// without `--release` (`cargo test -p scancraft-driver-revopoint --lib quicklz`): only there
    /// do arithmetic overflows panic instead of wrapping silently.
    #[test]
    fn truncated_blocks_give_errors() {
        let mut rng = Lcg(5);
        let mut dec = QuickLzDecompressor::new();
        for len in [30usize, 200, 3000] {
            for data in inputs(len, &mut rng) {
                let comp = ::quicklz::compress(&data, ::quicklz::CompressionLevel::Lvl1);
                let mut out = vec![0u8; len];
                for cut in 0..comp.len() {
                    assert!(dec.decompress(&comp[..cut], &mut out).is_err(), "len {len} cut {cut}");
                    let _ = dec.decompress_prefix(&comp[..cut], 76);
                    // The same cut with a header that agrees with it.
                    let mut cut_block = comp[..cut].to_vec();
                    if comp[0] & 2 == 2 && cut >= 9 {
                        cut_block[1..5].copy_from_slice(&(cut as u32).to_le_bytes());
                    } else if comp[0] & 2 == 0 && cut >= 3 {
                        cut_block[1] = cut as u8;
                    }
                    if let Ok(n) = dec.decompress(&cut_block, &mut out) {
                        assert_eq!(&out[..n], &data[..], "len {len} cut {cut}");
                    }
                    let _ = dec.decompress_prefix(&cut_block, 76);
                }
            }
        }
    }

    /// Random byte flips anywhere in a block and random garbage behind valid headers: `Ok` or
    /// `Err`, never a panic or an out-of-bounds access. As above, overflows are only caught by a
    /// run without `--release`.
    #[test]
    fn corrupt_blocks_never_panic() {
        let mut rng = Lcg(9);
        let mut dec = QuickLzDecompressor::new();
        for len in [12usize, 100, 215, 216, 1000, 20_000] {
            for data in inputs(len, &mut rng) {
                let comp = ::quicklz::compress(&data, ::quicklz::CompressionLevel::Lvl1);
                for _ in 0..300 {
                    let mut bad = comp.clone();
                    for _ in 0..1 + rng.next() % 4 {
                        let i = rng.next() as usize % bad.len();
                        bad[i] ^= 1 << (rng.next() % 8);
                    }
                    let mut out = vec![0u8; len + rng.next() as usize % 8];
                    if let Ok(n) = dec.decompress(&bad, &mut out) {
                        assert!(n <= out.len());
                    }
                    let _ = dec.decompress_prefix(&bad, 76);
                }
            }
        }
        for _ in 0..20_000 {
            let body_len = rng.next() as usize % 300;
            let dec_size = rng.next() as usize % 600;
            let mut block = vec![0x47];
            block.extend_from_slice(&((9 + body_len) as u32).to_le_bytes());
            block.extend_from_slice(&(dec_size as u32).to_le_bytes());
            block.extend((0..body_len).map(|_| rng.next() as u8));
            let mut out = vec![0u8; dec_size];
            if let Ok(n) = dec.decompress(&block, &mut out) {
                assert_eq!(n, dec_size);
            }
            let _ = dec.decompress_prefix(&block, 76);
        }
    }

    /// A compressed block made with a streaming buffer (flags bits 4-5) refers back to earlier
    /// blocks and is refused; a stored block is accepted whatever those bits say.
    #[test]
    fn a_streaming_block_is_refused() {
        let data: Vec<u8> = (0..5000u32).map(|i| (i % 13) as u8).collect();
        let mut block = ::quicklz::compress(&data, ::quicklz::CompressionLevel::Lvl1);
        assert_eq!(block[0], 0x47);
        let mut out = vec![0u8; data.len()];
        assert_eq!(decompress_quicklz_level1(&block, &mut out), Ok(data.len()));
        block[0] = 0x57;
        assert_eq!(decompress_quicklz_level1(&block, &mut out), Err("QuickLZ streaming blocks are not supported"));
        assert!(QuickLzDecompressor::new().decompress_prefix(&block, 76).is_err());
        let mut stored = vec![0x32];
        stored.extend_from_slice(&(9u32 + 4).to_le_bytes());
        stored.extend_from_slice(&4u32.to_le_bytes());
        stored.extend_from_slice(&[1, 2, 3, 4]);
        assert_eq!(decompress_quicklz_level1(&stored, &mut out), Ok(4));
        assert_eq!(out[..4], [1, 2, 3, 4]);
    }

    /// `copy_buffer_bytes` equals a byte-by-byte copy for every short distance, overlapping or
    /// not (no encoder writes distance 2, so the differential tests never reach it).
    #[test]
    fn copy_buffer_bytes_equals_a_byte_loop() {
        const LEN: usize = 360;
        let fresh: Vec<u8> = (0..LEN).map(|i| (i * 7 + 3) as u8).collect();
        for distance in 1..=20usize {
            for length in 1..=300usize {
                for start in 0..=16 {
                    let pos = start + distance;
                    let mut ours = fresh.clone();
                    copy_buffer_bytes(&mut ours, start, pos, length);
                    let mut want = fresh.clone();
                    for i in 0..length {
                        want[pos + i] = want[start + i];
                    }
                    assert!(ours == want, "start {start} distance {distance} length {length}");
                }
            }
        }
    }

    /// Decoding speed on the recorded depth frame (640 x 512 x 2 bytes):
    /// `cargo test --release -p scancraft-driver-revopoint --lib quicklz::tests::bench -- --ignored --nocapture`.
    #[test]
    #[ignore]
    fn bench_depth_frame() {
        let comp = std::fs::read("tests/fixtures/pop4_depth_frame.bin").expect("fixture");
        let mut out = vec![0u8; 655_360];
        let mut dec = QuickLzDecompressor::new();
        let runs = 200;
        for _ in 0..10 {
            assert_eq!(dec.decompress(&comp, &mut out), Ok(655_360));
        }
        let t = std::time::Instant::now();
        for _ in 0..runs {
            std::hint::black_box(dec.decompress(std::hint::black_box(&comp), &mut out).unwrap());
        }
        let ours = t.elapsed().as_secs_f64() * 1000.0 / runs as f64;
        let t = std::time::Instant::now();
        for _ in 0..runs {
            std::hint::black_box(dec.decompress_prefix(std::hint::black_box(&comp), 128).unwrap());
        }
        let prefix_us = t.elapsed().as_secs_f64() * 1e6 / runs as f64;
        let t = std::time::Instant::now();
        for _ in 0..runs {
            std::hint::black_box(::quicklz::decompress(&mut std::io::Cursor::new(std::hint::black_box(&comp)), u32::MAX).unwrap());
        }
        let crate_ms = t.elapsed().as_secs_f64() * 1000.0 / runs as f64;
        println!("depth frame: {ours:.3} ms/frame ({runs} runs), prefix 128 B {prefix_us:.2} us, quicklz crate {crate_ms:.3} ms/frame");
    }
}
