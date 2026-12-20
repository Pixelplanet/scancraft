//! The factory laser model `metroExtra.bin` (version 8/9) as stored on the POP 4
//! (`/data/camparam_blue/metroExtra.bin`, 42 624 bytes on the 2026-06-19 file).
//!
//! It is not a set of light planes: it is a **UV-to-UV model** per laser line and per image-row
//! segment, in the *rectified blue stereo frame* (`mapparamL.bin` / `mapparamR.bin`, principal
//! points from `pL` / `pR`). For a point on a laser line, a quadratic gives the column of the same
//! 3D point in the other camera at the same (rectified) row. The decoded planes (fit through
//! sampled left/right correspondences) match ScanCraft's independently calibrated set to a
//! median of 0.24 deg / 0.22 mm (worst 2.18 deg / 1.48 mm); the layout and the evidence are in
//! `docs/protocol/laser.md` §4.
//!
//! # File layout (version 8/9)
//!
//! ```text
//! 0   18  serial (NUL padded; never printed by this module)
//! 18  14  timestamp, ASCII digits (YYYYMMDDhhmmss)
//! 32   4  u32 version word (0x000a0309 on the 2026-06-19 file)
//! 36   8  section header, direction 0
//! 44     blocks, until the 0x0a 0x00 separator
//!      10  separator: 0x0a 0x00 + 8-byte section header of the next section
//!        ... blocks of direction 1
//!      10  separator: 0x0a 0x00 + 8-byte header of the single-line record
//!     320  single-line record (direction 2): 40 little-endian f64
//! ```
//!
//! A block is 88 little-endian `f64` (704 bytes):
//!
//! ```text
//! 0   5 x (v0, v1, c0..c5)   first group  ("left from right", five v bands)
//! 40  5 x (v0, v1, c0..c5)   second group ("right from left", five v bands)
//! 80  4 x (u, v)             four anchor points (role undecoded, see below)
//! ```
//!
//! The five bands are `v0..v1` = 0-204.8, 204.8-409.6, ..., 819.2-1024.0 (image rows). A band
//! evaluates `c0*x^2 + c1*x*v + c2*v^2 + c3*x + c4*v + c5`, where `x` is the column in the other
//! image and `v` the row (both rectified pixels).
//!
//! # The two groups and the duplicated blocks
//!
//! Each block holds both directions of the same relation: group 0 gives the left column from a
//! right column, group 1 gives the right column from a left column. Measured on the calibration
//! images (Steger centres, rectified with the same maps) group 0 tracks the detected right lines
//! to ~0.2-0.9 px; group 1 tracks them to ~0.4 px for direction 1 and ~1.7 px (a constant bias)
//! for direction 0. `right_from_left_refined` inverts group 0 numerically and is the better
//! left-to-right map.
//!
//! On this file each direction has **30 blocks**, but blocks 15-29 repeat the first group of
//! blocks 0-14 exactly; their second group is a copy of that first group (~1 px apart) and their
//! anchor points are shifted. That matches the log's two calibration stages ("origin" and
//! "returned"); the useful model is in the first 15 blocks, which is what [`MetroModel::planes`]
//! uses and what [`MetroModel::line`] returns.
//!
//! The four anchor points per block do not lie on the detected lines in raw or rectified
//! coordinates and are not used here; they are exposed as [`MetroBlock::anchors`].

use crate::planes::{fit_plane, LaserPlane};
use crate::stereo::Rectified;

/// Lines per cross-line direction (the POP 4 projector has 15 per direction).
pub const LINES_PER_DIRECTION: usize = 15;

/// Doubles per block (two groups of five segments plus four anchor points).
pub const BLOCK_DOUBLES: usize = 88;

/// Segments per group.
pub const SEGMENTS: usize = 5;

/// Height of one segment band in rectified image rows.
pub const SEGMENT_ROWS: f64 = 204.8;

/// Total height covered by the segments.
pub const IMAGE_ROWS: f64 = SEGMENT_ROWS * SEGMENTS as f64;

/// Width of the rectified blue frame the model is defined in, px. The decode only measured the
/// row bands (0..[`IMAGE_ROWS`]); the calibration images (`chkD0`/`chkD1`) are 1280 wide, which is
/// also the laser stream's width, so the model's columns are taken as 1280-frame pixels.
pub const MODEL_WIDTH: usize = 1280;

/// Height of the rectified blue frame the model is defined in, px ([`IMAGE_ROWS`]).
pub const MODEL_HEIGHT: usize = IMAGE_ROWS as usize;

const HEADER_LEN: usize = 44;
const BLOCK_BYTES: usize = BLOCK_DOUBLES * 8;
const SINGLE_DOUBLES: usize = 40;

/// Why a `metroExtra.bin` could not be parsed.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MetroError {
    /// Fewer bytes than the fixed header.
    Truncated,
    /// The timestamp field is not 14 ASCII digits.
    BadTimestamp,
    /// A block or the single-line record is cut short.
    BadRecord(&'static str),
    /// Segment bands do not chain (`v0`/`v1`) or a coefficient is not finite.
    BadSegment,
    /// Bytes remain that are neither blocks, a separator nor the single-line record.
    TrailingBytes,
}

impl std::fmt::Display for MetroError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Truncated => write!(f, "metroExtra.bin is shorter than its header"),
            Self::BadTimestamp => write!(f, "metroExtra.bin timestamp is not 14 ASCII digits"),
            Self::BadRecord(what) => write!(f, "metroExtra.bin has a truncated {what}"),
            Self::BadSegment => write!(f, "metroExtra.bin has an invalid segment band"),
            Self::TrailingBytes => write!(f, "metroExtra.bin has unexplained trailing bytes"),
        }
    }
}

impl std::error::Error for MetroError {}

/// One `v` band of one mapping: `c0*x^2 + c1*x*v + c2*v^2 + c3*x + c4*v + c5`, rectified pixels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MetroSegment {
    pub v0: f64,
    pub v1: f64,
    pub c: [f64; 6],
}

impl MetroSegment {
    /// Evaluates the quadratic at a column `x` (of the other image) and row `v`.
    pub fn eval(&self, x: f64, v: f64) -> f64 {
        let c = &self.c;
        c[0] * x * x + c[1] * x * v + c[2] * v * v + c[3] * x + c[4] * v + c[5]
    }
}

/// One laser line: five bands for each of the two mapping directions, plus four anchor points.
#[derive(Debug, Clone, PartialEq)]
pub struct MetroBlock {
    /// Group 0: left column from a right column (the file's first five rows).
    pub left_from_right: [MetroSegment; SEGMENTS],
    /// Group 1: right column from a left column (the file's last five rows).
    pub right_from_left: [MetroSegment; SEGMENTS],
    /// Four `(u, v)` anchors stored after the segments; role undecoded, not used.
    pub anchors: [(f64, f64); 4],
}

impl MetroBlock {
    fn segment(segments: &[MetroSegment; SEGMENTS], v: f64) -> &MetroSegment {
        let band = (v.clamp(0.0, IMAGE_ROWS - 1e-9) / SEGMENT_ROWS).floor() as usize;
        &segments[band.min(SEGMENTS - 1)]
    }

    /// The left-image column of the same 3D point, given its right-image column `u_right` and the
    /// (rectified) row `v`. This is the file's group 0 and the more accurate direction (~0.2-0.9 px
    /// against the calibration images).
    pub fn left_from_right(&self, u_right: f64, v: f64) -> f64 {
        Self::segment(&self.left_from_right, v).eval(u_right, v)
    }

    /// The right-image column of the same 3D point, given its left-image column `u_left` and the
    /// row `v`. This is the file's group 1 (as stored, ~0.4-1.7 px; see
    /// [`Self::right_from_left_refined`]).
    pub fn right_from_left(&self, u_left: f64, v: f64) -> f64 {
        Self::segment(&self.right_from_left, v).eval(u_left, v)
    }

    /// [`Self::right_from_left`] with the file's first group inverted numerically (the quadratic
    /// in `u_right`); the root nearest `u_left` is the physical one. `None` if the band's quadratic
    /// has no real root.
    pub fn right_from_left_refined(&self, u_left: f64, v: f64) -> Option<f64> {
        let s = Self::segment(&self.left_from_right, v);
        let a = s.c[0];
        let b = s.c[1] * v + s.c[3];
        let c = s.c[2] * v * v + s.c[4] * v + s.c[5] - u_left;
        if a.abs() < 1e-12 {
            return if b.abs() > 1e-12 { Some(-c / b) } else { None };
        }
        let disc = b * b - 4.0 * a * c;
        if disc < 0.0 {
            return None;
        }
        let root = disc.sqrt();
        let r1 = (-b + root) / (2.0 * a);
        let r2 = (-b - root) / (2.0 * a);
        // The two roots differ by ~1e5; the physical one is on the same side as the left column.
        Some(if (r1 - u_left).abs() <= (r2 - u_left).abs() {
            r1
        } else {
            r2
        })
    }
}

/// One section of the file (one cross-line direction): an 8-byte header and its blocks.
#[derive(Debug, Clone, PartialEq)]
pub struct MetroSection {
    /// The 8 header bytes, exposed verbatim (they differ per direction; not otherwise decoded).
    pub header: [u8; 8],
    pub blocks: Vec<MetroBlock>,
}

/// The single-line (direction 2) record: initial and fitted plane per camera and four anchors.
#[derive(Debug, Clone, PartialEq)]
pub struct SingleLine {
    pub header: [u8; 8],
    /// Initial and fitted `X = c0*Y^2 + c1*Y*Z + c2*Z^2 + c3*Y + c4*Z + c5` (mm, rectified blue
    /// left frame) for the left and the right camera; the fitted one is the usable model.
    pub left_initial: [f64; 6],
    pub left: [f64; 6],
    pub left_anchors: [(f64, f64); 4],
    pub right_initial: [f64; 6],
    pub right: [f64; 6],
    pub right_anchors: [(f64, f64); 4],
}

/// The whole decoded file.
#[derive(Debug, Clone, PartialEq)]
pub struct MetroModel {
    /// 14 ASCII digits `YYYYMMDDhhmmss` from the header.
    pub timestamp: String,
    /// The `u32` at offset 32 (0x000a0309 on the 2026-06-19 POP 4 file).
    pub version: u32,
    /// One section per cross-line direction (two on the POP 4).
    pub sections: Vec<MetroSection>,
    /// The single-line record, if the file has one.
    pub single: Option<SingleLine>,
    /// The serial field, kept private: it is a device serial and must never be printed or
    /// committed. Exposed only as a boolean so callers can tell a blank field from a real one.
    serial_present: bool,
}

impl MetroModel {
    /// Parses a `metroExtra.bin` image. See the module documentation for the layout.
    pub fn parse(bytes: &[u8]) -> Result<Self, MetroError> {
        if bytes.len() < HEADER_LEN {
            return Err(MetroError::Truncated);
        }
        let timestamp =
            std::str::from_utf8(&bytes[18..32]).map_err(|_| MetroError::BadTimestamp)?;
        if !timestamp.bytes().all(|b| b.is_ascii_digit()) {
            return Err(MetroError::BadTimestamp);
        }
        let serial_present = bytes[..18].iter().any(|&b| b != 0);
        let version = u32::from_le_bytes(bytes[32..36].try_into().unwrap());
        let mut pos = 36;
        let mut sections: Vec<MetroSection> = Vec::new();
        let mut single = None;
        loop {
            if pos + 8 > bytes.len() {
                return Err(MetroError::Truncated);
            }
            let mut header = [0u8; 8];
            header.copy_from_slice(&bytes[pos..pos + 8]);
            pos += 8;
            let mut blocks = Vec::new();
            while pos + BLOCK_BYTES <= bytes.len() && !is_separator(&bytes[pos..]) {
                blocks.push(parse_block(&bytes[pos..pos + BLOCK_BYTES])?);
                pos += BLOCK_BYTES;
            }
            if blocks.is_empty() {
                // A header with no blocks is the single-line record's header.
                if bytes.len() - pos == SINGLE_DOUBLES * 8 {
                    single = Some(parse_single(&bytes[pos..], header)?);
                    pos = bytes.len();
                }
                break;
            }
            sections.push(MetroSection { header, blocks });
            if pos == bytes.len() {
                break;
            }
            if is_separator(&bytes[pos..]) {
                pos += 2;
                continue;
            }
            return Err(MetroError::TrailingBytes);
        }
        if pos != bytes.len() {
            return Err(MetroError::TrailingBytes);
        }
        if sections.is_empty() {
            return Err(MetroError::BadRecord("section"));
        }
        Ok(Self {
            timestamp: timestamp.to_string(),
            version,
            sections,
            single,
            serial_present,
        })
    }

    /// The first block of every line of a section. Blocks 15-29 of a section repeat the first
    /// group of blocks 0-14 (the calibration's second pass), so only the first 15 are used; they
    /// are ordered by the line's left column (increasing). `None` if the section has fewer than
    /// [`LINES_PER_DIRECTION`] blocks.
    pub fn line(&self, direction: usize, line: usize) -> Option<&MetroBlock> {
        if line >= LINES_PER_DIRECTION {
            return None;
        }
        self.sections.get(direction)?.blocks.get(line)
    }

    /// Whether the header had a non-blank serial field (the value itself is never exposed).
    pub fn has_serial(&self) -> bool {
        self.serial_present
    }

    /// The cross-line direction (section index) of the app's rectified-slope family: +1 lines
    /// (positive `du/dv`) are direction 1, -1 lines are direction 0 (both on the development
    /// scanner, `docs/protocol/laser.md` §4). `None` for any other family.
    pub fn direction_for_family(family: i8) -> Option<usize> {
        match family {
            1 => Some(1),
            -1 => Some(0),
            _ => None,
        }
    }

    /// For a left-image point, the predicted right-image column for each of the 15 lines of a
    /// direction (line index and column, rectified pixels). This is what left/right line pairing
    /// needs: the candidate whose prediction is close to a detected right chain is the partner.
    pub fn right_candidates(&self, direction: usize, u_left: f64, v: f64) -> Vec<(usize, f64)> {
        let Some(section) = self.sections.get(direction) else {
            return Vec::new();
        };
        section
            .blocks
            .iter()
            .take(LINES_PER_DIRECTION)
            .enumerate()
            .map(|(line, block)| {
                let u = block
                    .right_from_left_refined(u_left, v)
                    .unwrap_or_else(|| block.right_from_left(u_left, v));
                (line, u)
            })
            .collect()
    }

    /// The same for a right-image point: the predicted left column of each line.
    pub fn left_candidates(&self, direction: usize, u_right: f64, v: f64) -> Vec<(usize, f64)> {
        let Some(section) = self.sections.get(direction) else {
            return Vec::new();
        };
        section
            .blocks
            .iter()
            .take(LINES_PER_DIRECTION)
            .enumerate()
            .map(|(line, block)| (line, block.left_from_right(u_right, v)))
            .collect()
    }

    /// The single-line (direction 2) light plane as the existing plane-pairing path uses it, in
    /// the rectified blue left optical frame (mm). The record's fitted left surface
    /// `X = c0*Y^2 + c1*Y*Z + c2*Z^2 + c3*Y + c4*Z + c5` is sampled over the working range and a
    /// linear plane is fitted to it: the app's own independently calibrated D2 plane lies within
    /// 0.3 mm in offset and 0.7 % in slope of that surface (`docs/protocol/laser.md` §4). `None`
    /// when the file has no single-line record.
    pub fn single_plane(&self) -> Option<LaserPlane> {
        let single = self.single.as_ref()?;
        let c = single.left;
        let mut points = Vec::with_capacity(25);
        // Working range at ~250-400 mm: rows map to about -100..+110 mm across at 300 mm.
        for zi in 0..5 {
            let z = 160.0 + 60.0 * zi as f64;
            for yi in 0..5 {
                let y = -90.0 + 45.0 * yi as f64;
                let x = c[0] * y * y + c[1] * y * z + c[2] * z * z + c[3] * y + c[4] * z + c[5];
                points.push(glam::Vec3::new(x as f32, y as f32, z as f32));
            }
        }
        let (normal, offset, _, _) = fit_plane(&points)?;
        // Calibrated planes are normalised with a positive offset; keep the same convention.
        let (normal, offset) = if offset < 0.0 { (-normal, -offset) } else { (normal, offset) };
        Some(LaserPlane { normal: normal.to_array(), offset, family: 0, support: points.len() as u32 })
    }

    /// Fits one 3D light plane per line of every section, in the rectified blue left optical
    /// frame (mm), ready for [`crate::planes::LaserPlaneSet`].
    ///
    /// The plane is recovered by evaluating the UV-to-UV model on a grid and triangulating with
    /// `rig`; on the 2026-06-19 POP 4 file this reproduces the planes ScanCraft calibrated from
    /// real scans to ~0.1-1 deg and ~0.1-1 mm (see `docs/protocol/laser.md` §4). The family is
    /// taken from the fitted normal's `y` sign, which matches the reference set's convention.
    pub fn planes(&self, rig: &Rectified) -> Vec<LaserPlane> {
        let mut out = Vec::new();
        for section in &self.sections {
            for block in section.blocks.iter().take(LINES_PER_DIRECTION) {
                if let Some(plane) = plane_of_block(block, rig) {
                    out.push(plane);
                }
            }
        }
        out
    }

    /// The light plane of one model line (direction 0 or 1, line 0..15) at `rig`, if its UV
    /// model can be fitted: for normals, which must never be the light sheet's own normal.
    pub fn line_plane(&self, rig: &Rectified, direction: usize, line: usize) -> Option<LaserPlane> {
        plane_of_block(self.line(direction, line)?, rig)
    }
}

/// The light plane through one model block, fitted from its UV-to-UV model at `rig`.
fn plane_of_block(block: &MetroBlock, rig: &Rectified) -> Option<LaserPlane> {
    let mut points = Vec::new();
    for i in 0..16 {
        let v = 80.0 + 880.0 * i as f64 / 15.0;
        for j in 0..12 {
            let u_right = 150.0 + 1000.0 * j as f64 / 11.0;
            let u_left = block.left_from_right(u_right, v);
            if !u_left.is_finite() || !(-300.0..1600.0).contains(&u_left) {
                continue;
            }
            if let Some(p) = rig.triangulate(u_left as f32, v as f32, u_right as f32) {
                if (50.0..3000.0).contains(&p.z) {
                    points.push(p);
                }
            }
        }
    }
    let (normal, offset, _, _) = fit_plane(&points)?;
    let (n, d) = if offset < 0.0 { (-normal, -offset) } else { (normal, offset) };
    let family = if n.y > 0.0 { -1 } else { 1 };
    // The family convention above is what `LaserPlaneSet::prune_to_fans` expects.
    Some(LaserPlane { normal: n.to_array(), offset: d, family, support: points.len() as u32 })
}

fn is_separator(bytes: &[u8]) -> bool {
    bytes.len() >= 2 && bytes[0] == 0x0a && bytes[1] == 0x00
}

fn read_f64(bytes: &[u8], i: usize) -> f64 {
    f64::from_le_bytes(bytes[i * 8..i * 8 + 8].try_into().unwrap())
}

fn parse_block(bytes: &[u8]) -> Result<MetroBlock, MetroError> {
    debug_assert_eq!(bytes.len(), BLOCK_BYTES);
    let mut groups = [[MetroSegment {
        v0: 0.0,
        v1: 0.0,
        c: [0.0; 6],
    }; SEGMENTS]; 2];
    for (gi, group) in groups.iter_mut().enumerate() {
        for (si, seg) in group.iter_mut().enumerate() {
            let base = gi * SEGMENTS + si;
            let v0 = read_f64(bytes, base * 8);
            let v1 = read_f64(bytes, base * 8 + 1);
            let mut c = [0.0; 6];
            for (k, ck) in c.iter_mut().enumerate() {
                *ck = read_f64(bytes, base * 8 + 2 + k);
            }
            if !(v1 > v0) || c.iter().any(|x| !x.is_finite()) {
                return Err(MetroError::BadSegment);
            }
            *seg = MetroSegment { v0, v1, c };
        }
        // The bands of one group must chain end to end.
        for si in 1..SEGMENTS {
            if (group[si].v0 - group[si - 1].v1).abs() > 1e-6 {
                return Err(MetroError::BadSegment);
            }
        }
    }
    let mut anchors = [(0.0, 0.0); 4];
    for (i, a) in anchors.iter_mut().enumerate() {
        *a = (read_f64(bytes, 80 + 2 * i), read_f64(bytes, 80 + 2 * i + 1));
    }
    let (left_from_right, right_from_left) = (groups[0], groups[1]);
    Ok(MetroBlock {
        left_from_right,
        right_from_left,
        anchors,
    })
}

fn parse_single(bytes: &[u8], header: [u8; 8]) -> Result<SingleLine, MetroError> {
    if bytes.len() != SINGLE_DOUBLES * 8 {
        return Err(MetroError::BadRecord("single-line record"));
    }
    let mut vals = [0.0f64; SINGLE_DOUBLES];
    for (i, v) in vals.iter_mut().enumerate() {
        *v = read_f64(bytes, i);
        if !v.is_finite() {
            return Err(MetroError::BadRecord("single-line record"));
        }
    }
    let plane = |o: usize| -> [f64; 6] { vals[o..o + 6].try_into().unwrap() };
    let anchors = |o: usize| -> [(f64, f64); 4] {
        std::array::from_fn(|i| (vals[o + 2 * i], vals[o + 2 * i + 1]))
    };
    Ok(SingleLine {
        header,
        left_initial: plane(0),
        left: plane(6),
        left_anchors: anchors(12),
        right_initial: plane(20),
        right: plane(26),
        right_anchors: anchors(32),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Builds a synthetic file: two sections with `blocks_per_section` blocks and the
    /// single-line record. The block coefficients are a chosen quadratic per band.
    fn synthetic(blocks_per_section: usize, timestamp: &str) -> Vec<u8> {
        let mut out = Vec::new();
        out.extend_from_slice(b"000000000B0S00E1B\0");
        out.extend_from_slice(timestamp.as_bytes());
        out.extend_from_slice(&0x000a0309u32.to_le_bytes());
        for arg in 0..2u8 {
            if arg > 0 {
                out.extend_from_slice(&[0x0a, 0x00]);
            }
            out.extend_from_slice(&[0x80, 0x52, 0x01, 0x0f, 0x58, arg, 0x02, 0x04]);
            for k in 0..blocks_per_section {
                for group in 0..2 {
                    for seg in 0..SEGMENTS {
                        let v0 = seg as f64 * SEGMENT_ROWS;
                        let v1 = v0 + SEGMENT_ROWS;
                        out.extend_from_slice(&v0.to_le_bytes());
                        out.extend_from_slice(&v1.to_le_bytes());
                        // Group 0: left = x - 0.5 v + 100; group 1: right = x + 0.5 v - 100.
                        let coeffs = if group == 0 {
                            [0.0, 0.0, 0.0, 1.0, -0.5, 100.0 + k as f64]
                        } else {
                            [0.0, 0.0, 0.0, 1.0, 0.5, -100.0 + k as f64]
                        };
                        for x in coeffs {
                            out.extend_from_slice(&x.to_le_bytes());
                        }
                    }
                }
                for i in 0..4 {
                    out.extend_from_slice(&(i as f64 * 10.0).to_le_bytes());
                    out.extend_from_slice(&(i as f64 * 20.0).to_le_bytes());
                }
            }
        }
        out.extend_from_slice(&[0x0a, 0x00]);
        out.extend_from_slice(&[0x40, 0x01, 0x02, 0x01, 0x14, 0x02, 0x02, 0x04]);
        let mut vals = [0.0f64; SINGLE_DOUBLES];
        // left initial, left fitted, 4 anchors, right initial, right fitted, 4 anchors
        vals[5] = 59.0;
        vals[11] = 59.25;
        vals[25] = -59.0;
        vals[31] = -59.25;
        for v in vals {
            out.extend_from_slice(&v.to_le_bytes());
        }
        out
    }

    #[test]
    fn parses_the_layout_and_sections() {
        let model = MetroModel::parse(&synthetic(15, "20260619142306")).unwrap();
        assert_eq!(model.timestamp, "20260619142306");
        assert_eq!(model.version, 0x000a0309);
        assert_eq!(model.sections.len(), 2);
        assert_eq!(model.sections[0].blocks.len(), 15);
        assert_eq!(model.sections[0].header[5], 0);
        assert_eq!(model.sections[1].header[5], 1);
        let single = model.single.as_ref().unwrap();
        assert_eq!(single.header[1], 0x01);
        assert_eq!(single.left[5], 59.25);
        assert_eq!(single.right[5], -59.25);
        assert!(model.has_serial());
    }

    #[test]
    fn parses_thirty_blocks_per_section() {
        let model = MetroModel::parse(&synthetic(30, "20260619142306")).unwrap();
        assert_eq!(model.sections[0].blocks.len(), 30);
        assert!(model.line(0, 14).is_some());
        assert_eq!(model.line(0, 15), None);
        assert_eq!(
            model
                .planes(&Rectified {
                    f: 1480.0,
                    cx_left: 340.0,
                    cx_right: 950.0,
                    cy: 485.0,
                    baseline_mm: 118.6
                })
                .len(),
            30
        );
    }

    #[test]
    fn evaluates_both_groups_per_band() {
        let model = MetroModel::parse(&synthetic(15, "20260619142306")).unwrap();
        let block = model.line(0, 0).unwrap();
        // Segment 2 covers rows 409.6..614.4.
        let v = 500.0;
        assert!((block.left_from_right(300.0, v) - (400.0 - 0.5 * v)).abs() < 1e-9);
        assert!((block.right_from_left(700.0, v) - (600.0 + 0.5 * v)).abs() < 1e-9);
        // The refined map inverts group 0.
        let u_left = block.left_from_right(321.0, v);
        let back = block.right_from_left_refined(u_left, v).unwrap();
        assert!((back - 321.0).abs() < 1e-6, "{back}");
        // Candidates for all 15 lines, in line order.
        let cands = model.right_candidates(0, 321.0, v);
        assert_eq!(cands.len(), LINES_PER_DIRECTION);
        assert!(cands.windows(2).all(|w| w[0].0 + 1 == w[1].0));
        for (line, u) in cands {
            let expected = model
                .line(0, line)
                .unwrap()
                .right_from_left_refined(321.0, v)
                .unwrap();
            assert!((u - expected).abs() < 1e-9, "{line}");
        }
        assert_eq!(model.right_candidates(5, 321.0, v).len(), 0);
    }

    #[test]
    fn rejects_bad_input() {
        assert_eq!(MetroModel::parse(&[]), Err(MetroError::Truncated));
        let mut bad = synthetic(15, "20260619142306");
        bad[18] = b'x';
        assert_eq!(MetroModel::parse(&bad), Err(MetroError::BadTimestamp));
        let short = synthetic(15, "20260619142306");
        assert_eq!(
            MetroModel::parse(&short[..short.len() - 8]),
            Err(MetroError::TrailingBytes)
        );
        let mut broken = synthetic(15, "20260619142306");
        // Break the chain between the first and second band of block 0.
        broken[108..116].copy_from_slice(&(-1.0f64).to_le_bytes());
        assert!(matches!(
            MetroModel::parse(&broken),
            Err(MetroError::BadSegment)
        ));
    }

    /// A fronto-parallel plane `Z = z0` maps exactly to `u_right = u_left + k` with
    /// `k = (cx_right - cx_left) - f * B / z0`. Blocks built from that give the plane back.
    #[test]
    fn planes_recover_a_synthetic_fronto_parallel_plane() {
        let (f, cx_left, cx_right, cy, baseline) =
            (1480.0f64, 340.0f64, 950.0f64, 485.0f64, 118.6f64);
        let z0 = 300.0;
        let k = (cx_right - cx_left) - f * baseline / z0;
        let rig = Rectified {
            f: f as f32,
            cx_left: cx_left as f32,
            cx_right: cx_right as f32,
            cy: cy as f32,
            baseline_mm: baseline as f32,
        };
        let model = {
            let mut m = MetroModel::parse(&synthetic(15, "20260619142306")).unwrap();
            for section in &mut m.sections {
                for block in &mut section.blocks {
                    for seg in &mut block.left_from_right {
                        seg.c = [0.0, 0.0, 0.0, 1.0, 0.0, -k];
                    }
                    for seg in &mut block.right_from_left {
                        seg.c = [0.0, 0.0, 0.0, 1.0, 0.0, k];
                    }
                }
            }
            m
        };
        let planes = model.planes(&rig);
        assert_eq!(planes.len(), 30);
        for p in planes {
            let n = p.normal;
            assert!((n[2].abs() - 1.0).abs() < 1e-3, "{n:?}");
            assert!((p.offset as f64 - z0).abs() < 0.01, "{}", p.offset);
        }
    }
}
