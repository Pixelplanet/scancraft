//! The scanner's own calibration file, `camparam.yaml`, read off the device at connect time
//! (`link::CAMPARAM_PATH`). It is per device: never ship one, never commit one.
//!
//! The file is OpenCV `FileStorage` YAML (`%YAML:1.0`): scalar keys such as `deviceID: "..."`,
//! `width: "1600"`, `height: "1200"`, and matrices written as
//!
//! ```text
//! pL: !!opencv-matrix
//!    rows: 3
//!    cols: 4
//!    dt: d
//!    data: [ 2.08e+03, 0., 7.95e+02, 0., 0.,
//!        2.08e+03, 1.14e+03, 0., 0., 0., 1.,
//!        0. ]
//! ```
//!
//! (`data` may wrap over several lines). It holds the raw stereo calibration (`cameraMatrixL/R`,
//! `distCoeffL/R`, `steroRotation`, `steroTranslation` - sic) and the rectified projections
//! `pL` / `pR` and `Q`.
//!
//! **Which camera the depth map is in** (measured by Sirgio Datum on a 20 mm dot board,
//! `docs/protocol/metrox.md`): the rectified LEFT camera, i.e. pixel grid = `pL`, depth = z along
//! the rectified optical axis, no lens distortion. `cameraMatrixL` is the raw left camera; using it
//! shears the cloud by ~0.24 z, so it is never used as a fallback.

use scancraft_core::PinholeIntrinsics;

/// Calibration resolution when the file does not say (`width` / `height` keys).
pub const DEFAULT_WIDTH: u32 = 1600;
pub const DEFAULT_HEIGHT: u32 = 1200;

#[derive(Clone, PartialEq)]
pub struct CamParam {
    /// Resolution the matrices refer to (`width` / `height`, default 1600 x 1200).
    pub width: u32,
    pub height: u32,
    /// `pL`, row-major 3x4.
    pub p_left: [f64; 12],
    /// `cameraMatrixL`, row-major 3x3, when present (kept for reference only).
    pub camera_matrix_left: Option<[f64; 9]>,
    /// The first `deviceID` value (the device serial: never log or commit it).
    pub device_id: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum CamParamError {
    /// A required matrix is missing (the name says which).
    #[error("camparam.yaml has no {0} matrix")]
    Missing(&'static str),
    /// A matrix is malformed: wrong element count for rows x cols, or a value that is not a number.
    #[error("camparam.yaml matrix {name}: {why}")]
    Malformed { name: &'static str, why: String },
}

impl std::fmt::Debug for CamParam {
    /// `device_id` is the device serial: Debug never prints it, so a `{:?}` in a log or a
    /// test failure cannot leak it.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CamParam")
            .field("width", &self.width)
            .field("height", &self.height)
            .field("p_left", &self.p_left)
            .field("camera_matrix_left", &self.camera_matrix_left)
            .field("device_id", &self.device_id.as_ref().map(|_| "<redacted>"))
            .finish()
    }
}

impl CamParam {
    /// Parses the file. `pL` (3x4, 12 values) is required; `cameraMatrixL` (3x3) is optional;
    /// `width`/`height` may be quoted or not; when a key appears twice the first one counts.
    /// A present but unreadable value (a `width` of 0 or a non-numeric token in a matrix) is
    /// `Malformed`, never silently skipped or defaulted.
    pub fn parse(text: &str) -> Result<CamParam, CamParamError> {
        let mut width = None;
        let mut height = None;
        let mut device_id = None;

        // Parse line by line. OpenCV FileStorage YAML is simple enough for a hand parser.
        for line in text.lines() {
            let trimmed = line.trim();

            if trimmed.is_empty() || trimmed.starts_with('%') || trimmed == "---" {
                continue;
            }

            // Scalar keys: deviceID, width, height (quoted or not)
            if let Some(rest) = trimmed.strip_prefix("deviceID:") {
                if device_id.is_none() {
                    let val = rest.trim().trim_matches('"');
                    device_id = Some(val.to_string());
                }
            } else if let Some(rest) = trimmed.strip_prefix("width:") {
                if width.is_none() {
                    width = Some(parse_size(rest.trim().trim_matches('"'), "width")?);
                }
            } else if let Some(rest) = trimmed.strip_prefix("height:") {
                if height.is_none() {
                    height = Some(parse_size(rest.trim().trim_matches('"'), "height")?);
                }
            }
        }

        // Parse matrices: look for !!opencv-matrix blocks. Data can span lines.
        let p_left = parse_matrix(text, "pL")?;
        let camera_matrix_left = parse_matrix_optional(text, "cameraMatrixL")?;

        Ok(CamParam {
            width: width.unwrap_or(DEFAULT_WIDTH),
            height: height.unwrap_or(DEFAULT_HEIGHT),
            p_left: p_left.ok_or(CamParamError::Missing("pL"))?,
            camera_matrix_left,
            device_id,
        })
    }

    /// The depth camera at a frame size: `pL`'s fx, fy, cx, cy scaled by `width / self.width`
    /// and `height / self.height` (800x600 = half of everything).
    pub fn depth_intrinsics(&self, width: u32, height: u32) -> PinholeIntrinsics {
        let sx = width as f32 / self.width as f32;
        let sy = height as f32 / self.height as f32;

        // pL is row-major 3x4. Row 0 has [fx, 0, cx, tx], row 1 has [0, fy, cy, ty].
        PinholeIntrinsics {
            fx: (self.p_left[0] * sx as f64) as f32,
            fy: (self.p_left[5] * sy as f64) as f32,
            cx: (self.p_left[2] * sx as f64) as f32,
            cy: (self.p_left[6] * sy as f64) as f32,
        }
    }
}

/// A `width` / `height` scalar: a positive whole number, quoted or not. Anything else (including
/// 0, which would divide by zero in `depth_intrinsics`) is malformed.
fn parse_size(value: &str, name: &'static str) -> Result<u32, CamParamError> {
    match value.parse::<u32>() {
        Ok(v) if v > 0 => Ok(v),
        _ => Err(CamParamError::Malformed { name, why: format!("'{value}' is not a positive whole number") }),
    }
}

/// Parse a required matrix (pL). Returns Err(Missing) if not found.
fn parse_matrix(text: &str, name: &'static str) -> Result<Option<[f64; 12]>, CamParamError> {
    let result = parse_opencv_matrix_generic::<12>(text, name)?;
    Ok(result)
}

/// Parse an optional matrix (cameraMatrixL). Returns Ok(None) if not found.
fn parse_matrix_optional(text: &str, name: &'static str) -> Result<Option<[f64; 9]>, CamParamError> {
    let result = parse_opencv_matrix_generic::<9>(text, name)?;
    Ok(result)
}

/// Generic matrix parser for fixed-size arrays. Returns None if the key is not present.
fn parse_opencv_matrix_generic<const N: usize>(text: &str, name: &'static str) -> Result<Option<[f64; N]>, CamParamError> {
    let mut lines = text.lines().peekable();
    
    while let Some(line) = lines.next() {
        if line.trim_start().starts_with(&format!("{}:", name)) {
            // Found the matrix header. Now parse rows, cols, dt, data.
            let mut rows: Option<u32> = None;
            let mut cols: Option<u32> = None;
            let mut data_str = String::new();

            while let Some(line) = lines.next() {
                let trimmed = line.trim_start();

                if let Some(rest) = trimmed.strip_prefix("rows:") {
                    rows = Some(rest.trim().parse::<u32>().map_err(|_| CamParamError::Malformed {
                        name,
                        why: format!("rows '{}' is not a whole number", rest.trim()),
                    })?);
                } else if let Some(rest) = trimmed.strip_prefix("cols:") {
                    cols = Some(rest.trim().parse::<u32>().map_err(|_| CamParamError::Malformed {
                        name,
                        why: format!("cols '{}' is not a whole number", rest.trim()),
                    })?);
                } else if trimmed.starts_with("dt:") {
                    // Skip dt line
                } else if let Some(rest) = trimmed.strip_prefix("data:") {
                    data_str.push_str(rest);
                    
                    // Data may span multiple lines until we hit ']'
                    while !data_str.contains(']') {
                        if let Some(next_line) = lines.next() {
                            data_str.push_str(next_line.trim());
                        } else {
                            break;
                        }
                    }
                    break;
                } else if trimmed.is_empty() || (!trimmed.starts_with("rows:") && !trimmed.starts_with("cols:") && !trimmed.starts_with("dt:") && !trimmed.starts_with("data:")) {
                    // We've hit the next key or end of matrix block. Stop looking for this matrix's data.
                    break;
                }
            }

            let rows = rows.ok_or_else(|| CamParamError::Malformed { name, why: "missing rows".to_string() })?;
            let cols = cols.ok_or_else(|| CamParamError::Malformed { name, why: "missing cols".to_string() })?;
            
            // Extract data between [ and ]
            let start_idx = data_str.find('[').ok_or_else(|| CamParamError::Malformed { name, why: "no opening bracket in data".to_string() })?;
            let end_idx = data_str.find(']').ok_or_else(|| CamParamError::Malformed { name, why: "no closing bracket in data".to_string() })?;
            
            if start_idx >= end_idx {
                return Err(CamParamError::Malformed { name, why: "invalid data brackets".to_string() });
            }

            let inner = &data_str[start_idx + 1..end_idx];
            // Every token between the brackets must be a finite number; an empty token (a
            // trailing comma) is skipped, anything else is malformed, not silently dropped.
            let mut values: Vec<f64> = Vec::new();
            for token in inner.split(',') {
                let token = token.trim();
                if token.is_empty() {
                    continue;
                }
                match token.parse::<f64>() {
                    Ok(v) if v.is_finite() => values.push(v),
                    _ => {
                        return Err(CamParamError::Malformed { name, why: format!("'{token}' is not a finite number") });
                    }
                }
            }

            // rows x cols must be the size this parser expects, computed without overflow.
            if rows as u64 * cols as u64 != N as u64 {
                return Err(CamParamError::Malformed {
                    name,
                    why: format!("{rows}x{cols} is not the expected {N} elements"),
                });
            }

            if values.len() != N {
                return Err(CamParamError::Malformed {
                    name,
                    why: format!("expected {N} values for {rows}x{cols}, found {}", values.len()),
                });
            }

            let mut arr = [0.0; N];
            arr.copy_from_slice(&values);

            return Ok(Some(arr));
        }
    }

    Ok(None)
}

/// The calibration bytes with the device serial removed, for the copies `recording_info` hands
/// out (the app saves them with every project, and projects are shared): every occurrence of
/// `serial` becomes as many `0`, and each `deviceID:` line is emptied whatever it held (that is
/// where the serial lives). The calibration values are untouched - nothing reads the serial
/// back. The same idea as the POP 4 driver's `calibration::redact_serial`.
pub fn redact_serial(bytes: &[u8], serial: Option<&str>) -> Vec<u8> {
    let mut out = bytes.to_vec();
    if let Some(sn) = serial.map(str::trim).filter(|s| s.len() >= 4) {
        let sn = sn.as_bytes();
        let mut i = 0;
        while i + sn.len() <= out.len() {
            if &out[i..i + sn.len()] == sn {
                out[i..i + sn.len()].fill(b'0');
                i += sn.len();
            } else {
                i += 1;
            }
        }
    }
    // Well-formed files: empty each `deviceID:` line, keeping the indentation and the line
    // ending. (A deviceID can differ from the USB serial, so the line is emptied whatever it
    // held, not just when it matches `serial`.)
    if let Ok(text) = std::str::from_utf8(&out) {
        if text.lines().any(|l| l.trim_start().starts_with("deviceID:")) {
            let mut redacted = String::with_capacity(text.len());
            for line in text.split_inclusive('\n') {
                let body = line.strip_suffix('\n').unwrap_or(line);
                let body = body.strip_suffix('\r').unwrap_or(body);
                // A `deviceID:` with nothing after it has its value on the next line: that form is
                // left to the byte scan below, which blanks the value where it is.
                let value_here = body.trim_start().strip_prefix("deviceID:").is_some_and(|v| !v.trim().is_empty());
                if value_here {
                    // Keep the indentation and the original line ending, empty the value.
                    let indent = body.len() - body.trim_start().len();
                    redacted.push_str(&body[..indent]);
                    redacted.push_str("deviceID: \"\"");
                    redacted.push_str(&line[body.len()..]);
                } else {
                    redacted.push_str(line);
                }
            }
            out = redacted.into_bytes();
        }
    }
    // Catch-all for what the line pass cannot see (review follow-up): flow-style YAML
    // (`{deviceID: "..."}`), a file that is not valid UTF-8, a key that does not start its
    // line. Without it only the exact USB serial string would be zeroed there and a deviceID
    // differing from it would survive.
    blank_device_id_values(&mut out);
    out
}

/// Blank every `deviceID` value in place (same length), for the forms the line-based pass in
/// [`redact_serial`] cannot see: flow style (`{deviceID: X}`), quoted keys (`"deviceID": X`,
/// `'deviceID': X`), a list item (`- deviceID: X`), old-Mac `\r` line ends and a value on the
/// next line. A key counts only at a key position - the previous non-blank byte is a line start
/// (`\n` or `\r`), `{`, `,` or `-` - so a `deviceID` inside another key's quoted value is left
/// alone. Runs after the line pass, whose emptied `deviceID: ""` lines it leaves untouched (an
/// empty value blanks to nothing).
fn blank_device_id_values(out: &mut [u8]) {
    const KEY: &[u8] = b"deviceID";
    let blank = |b: u8| matches!(b, b' ' | b'\t');
    let mut i = 0;
    while i + KEY.len() <= out.len() {
        if &out[i..i + KEY.len()] != KEY {
            i += 1;
            continue;
        }
        // A quoted key: the same quote right before and right after the name.
        let (key_start, mut p) = match (i.checked_sub(1).map(|j| out[j]), out.get(i + KEY.len()).copied()) {
            (Some(q @ (b'"' | b'\'')), Some(r)) if q == r => (i - 1, i + KEY.len() + 1),
            _ => (i, i + KEY.len()),
        };
        let prev = out[..key_start].iter().rev().find(|&&b| !blank(b)).copied();
        if !matches!(prev, None | Some(b'\n') | Some(b'\r') | Some(b'{') | Some(b',') | Some(b'-')) {
            i += KEY.len();
            continue;
        }
        // Skip blanks, require ':', skip blanks: the value starts here.
        while p < out.len() && blank(out[p]) {
            p += 1;
        }
        if p >= out.len() || out[p] != b':' {
            i += KEY.len();
            continue;
        }
        p += 1;
        while p < out.len() && blank(out[p]) {
            p += 1;
        }
        // Nothing after the colon on this line: the value is on the next line.
        if p < out.len() && matches!(out[p], b'\r' | b'\n') {
            if out[p] == b'\r' && out.get(p + 1) == Some(&b'\n') {
                p += 1;
            }
            p += 1;
            while p < out.len() && blank(out[p]) {
                p += 1;
            }
        }
        if p < out.len() && matches!(out[p], b'"' | b'\'') {
            // Quoted value: blank up to the closing quote (in double quotes a backslash escapes
            // the next byte), or to the line end when the quote is never closed.
            let quote = out[p];
            let start = p + 1;
            let mut q = start;
            while q < out.len() && out[q] != quote && !matches!(out[q], b'\n' | b'\r') {
                q += if quote == b'"' && out[q] == b'\\' && q + 1 < out.len() { 2 } else { 1 };
            }
            out[start..q].fill(b'0');
            i = q.max(i + KEY.len());
        } else {
            // Bare value: blank to the end of the line or the flow entry.
            let start = p;
            let mut q = start;
            while q < out.len() && !matches!(out[q], b'\n' | b'\r' | b',' | b'}') {
                q += 1;
            }
            out[start..q].fill(b'0');
            i = q.max(i + KEY.len());
        }
    }
}
