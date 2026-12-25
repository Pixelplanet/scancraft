//! Reader of `.sfscan`, the recordings of the headset app.
//!
//! Little endian. A 64-byte header (magic `SFSCAN01`, image size, intrinsics, metres per depth
//! unit, camera pose on the head), then per frame a 48-byte header (`FRAM`, number, time, head
//! pose, reserved), 16-bit depth and 8-bit RGB aligned to it. Poses are a quaternion x y z w and
//! a position in metres; room and head axes follow OpenXR (X right, Y up, Z backward), camera axes
//! are X right, Y down, Z forward. The layout is defined in `overlay/README.md` of the
//! Steamframe-3D-Scanner repository.

use std::fs::File;
use std::io::{BufReader, ErrorKind, Read};
use std::path::Path;

use glam::{Mat3, Quat, Vec3};

pub const MAGIC: &[u8] = b"SFSCAN01";
const FILE_HEADER: usize = 64;
const FRAME_HEADER: usize = 48;
/// Larger images than this mean a damaged header.
const MAX_SIDE: i32 = 4096;

#[derive(Debug, thiserror::Error)]
pub enum RecordingError {
    #[error("{0}")]
    Io(#[from] std::io::Error),
    #[error("not a headset recording this version can read")]
    Magic,
    #[error("the recording is damaged: {0}")]
    Damaged(String),
    #[error("the recording holds no complete frame")]
    Empty,
}

/// The depth camera: pinhole, pixel centres at integer coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Camera {
    pub width: usize,
    pub height: usize,
    pub fx: f32,
    pub fy: f32,
    pub cx: f32,
    pub cy: f32,
    pub mm_per_unit: f32,
}

/// Where the camera was: `room = rotation * camera + position`, mm, room axes Z up.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CameraPose {
    pub rotation: Mat3,
    pub position: Vec3,
}

pub struct Frame {
    pub index: u32,
    pub time_ns: i64,
    /// `None` when the recorded head pose is not a pose.
    pub camera: Option<CameraPose>,
    pub depth: Vec<u16>,
    /// RGB, three bytes per depth pixel.
    pub color: Vec<u8>,
}

/// A recording, read frame by frame (they take about 23 MB per second).
pub struct Recording {
    file: BufReader<File>,
    pub camera: Camera,
    head_from_camera: (Quat, Vec3),
    cut_off: bool,
}

fn f32_at(b: &[u8], at: usize) -> f32 {
    f32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

fn i32_at(b: &[u8], at: usize) -> i32 {
    i32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// Quaternion x y z w and position (metres); `None` unless finite with a usable rotation.
fn pose_at(b: &[u8], at: usize) -> Option<(Quat, Vec3)> {
    let v: [f32; 7] = std::array::from_fn(|i| f32_at(b, at + 4 * i));
    let q = Quat::from_xyzw(v[0], v[1], v[2], v[3]);
    let ok = v.iter().all(|x| x.is_finite()) && (q.length() - 1.0).abs() < 0.1;
    ok.then(|| (q.normalize(), Vec3::new(v[4], v[5], v[6])))
}

/// OpenXR room axes (Y up, Z backward) to ScanCraft's (Z up, Y forward).
fn z_up(v: Vec3) -> Vec3 {
    Vec3::new(v.x, -v.z, v.y)
}

impl Recording {
    pub fn open(path: &Path) -> Result<Self, RecordingError> {
        let mut file = BufReader::with_capacity(1 << 20, File::open(path)?);
        let mut h = [0u8; FILE_HEADER];
        file.read_exact(&mut h).map_err(|e| if e.kind() == ErrorKind::UnexpectedEof { RecordingError::Magic } else { e.into() })?;
        if &h[..8] != MAGIC {
            return Err(RecordingError::Magic);
        }
        let (width, height) = (i32_at(&h, 8), i32_at(&h, 12));
        if !(1..=MAX_SIDE).contains(&width) || !(1..=MAX_SIDE).contains(&height) {
            return Err(RecordingError::Damaged(format!("image size {width} x {height}")));
        }
        let camera = Camera {
            width: width as usize,
            height: height as usize,
            fx: f32_at(&h, 16),
            fy: f32_at(&h, 20),
            cx: f32_at(&h, 24),
            cy: f32_at(&h, 28),
            mm_per_unit: f32_at(&h, 32) * 1000.0,
        };
        let positive = |v: f32| v.is_finite() && v > 0.0;
        if !positive(camera.fx) || !positive(camera.fy) || !positive(camera.mm_per_unit) || !camera.cx.is_finite() || !camera.cy.is_finite() {
            return Err(RecordingError::Damaged("camera calibration".into()));
        }
        let head_from_camera = pose_at(&h, 36).ok_or_else(|| RecordingError::Damaged("camera position on the headset".into()))?;
        Ok(Self { file, camera, head_from_camera, cut_off: false })
    }

    /// The next frame, `None` at the end. A last frame that was cut off is left out.
    pub fn next_frame(&mut self) -> Result<Option<Frame>, RecordingError> {
        let mut h = [0u8; FRAME_HEADER];
        let got = read_up_to(&mut self.file, &mut h)?;
        if got < FRAME_HEADER {
            self.cut_off |= got > 0;
            return Ok(None);
        }
        if &h[..4] != b"FRAM" {
            return Err(RecordingError::Damaged("a frame does not start where it should".into()));
        }
        let pixels = self.camera.width * self.camera.height;
        let mut raw = vec![0u8; pixels * 2];
        let mut color = vec![0u8; pixels * 3];
        if read_up_to(&mut self.file, &mut raw)? < raw.len() || read_up_to(&mut self.file, &mut color)? < color.len() {
            self.cut_off = true;
            return Ok(None);
        }
        let camera = pose_at(&h, 16).map(|(q, p)| {
            let (mount_q, mount_p) = self.head_from_camera;
            let rotation = Mat3::from_quat(q * mount_q);
            CameraPose {
                rotation: Mat3::from_cols(z_up(rotation.x_axis), z_up(rotation.y_axis), z_up(rotation.z_axis)),
                position: z_up(q * mount_p + p) * 1000.0,
            }
        });
        Ok(Some(Frame {
            index: i32_at(&h, 4) as u32,
            time_ns: i64::from_le_bytes(h[8..16].try_into().expect("8 bytes")),
            camera,
            depth: raw.chunks_exact(2).map(|b| u16::from_le_bytes([b[0], b[1]])).collect(),
            color,
        }))
    }

    /// Whether the end that [`next_frame`](Self::next_frame) reached was in the middle of a frame.
    pub fn cut_off(&self) -> bool {
        self.cut_off
    }
}

/// Fills `out` as far as the file goes; returns the bytes read.
fn read_up_to(file: &mut impl Read, out: &mut [u8]) -> std::io::Result<usize> {
    let mut n = 0;
    while n < out.len() {
        match file.read(&mut out[n..]) {
            Ok(0) => break,
            Ok(k) => n += k,
            Err(e) if e.kind() == ErrorKind::Interrupted => {}
            Err(e) => return Err(e),
        }
    }
    Ok(n)
}
