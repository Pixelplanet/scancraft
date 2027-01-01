//! Project folders (`docs/architecture/scan-sessions.md`, section 8; `docs/open-issues.md` 4.1):
//!
//! ```text
//! <project>/<name>.scancraft         the project file: passes, modes, alignments, settings,
//!                                    output metadata (JSON; opened by double-click)
//! <project>/pass-<id>/keyframes.bin  the pass's keyframes (poses + packed points)
//! <project>/pass-<id>/surface.ply    an imported pass's surface (app)
//! <project>/pass-<id>/cleaned.ply    a cleaned pass's surface (+ cleaned_observations.bin) (app)
//! <project>/pass-<id>/object.bin     the pass's object labels (app)
//! <project>/pass-<id>/rgb/           colour keyframes: view-<index>.jpg + keyframes.json (app)
//! <project>/pass-<id>/raw.bin        optional raw recording (referenced, not written here)
//! <project>/pass-<id>/markers.json   optional marker map (pass frame, mm)
//! <project>/outputs/*.ply            derived results (re-computable)
//! <project>/.scancraft.lock          while the project is open ([`crate::lock`])
//! ```
//!
//! The project file stores scan settings and device information as free-form JSON so the format
//! does not break when those structures grow. Fields this version does not know (at the top level
//! and in a pass) are kept: they are read into `other` and a save writes them back, also those of
//! the file a save replaces when the caller did not read them (forward compatibility: a project
//! saved by a later version and saved again here keeps that version's additions). Every path in
//! it is relative to the project folder. One project per folder: a folder with two `.scancraft`
//! files is refused rather than guessed at, since both would share the pass data. A project file
//! keeps its file name when the project is renamed; a new folder's file is named after the
//! project ([`project_file_for_save`]).
//!
//! **Older projects** (before 2026-11-26) have `project.json` instead, with the same content;
//! they keep opening. Saving such a project writes `<name>.scancraft` and then replaces
//! `project.json` with a small *moved* stub (format [`MOVED_STUB_FORMAT`], no passes, `moved_to`
//! naming the new file). An older ScanCraft opening the folder then refuses it as "saved by a
//! newer version" instead of opening the stale copy, and this version ignores the stub when the
//! `.scancraft` file is there (and says that file is missing when it is not). The stub is kept,
//! not deleted, so that the older app's message is that one rather than "holds no project.json".
//! Should a save stop between the two steps, both files are real; the `.scancraft` file is the
//! newer one and is the one used ([`locate`]).
//!
//! Every file of a save is written into the save's own folder first; once all are written they
//! are swapped in with replacing renames, the project file last ([`fsutil::save::save_set`]). A
//! save that fails or is cut off while writing leaves the previous project as it was; one cut off
//! during the swap is finished by the next open or save.
//!
//! A bundle (`<name>.scancraftz`, [`crate::bundle`]) is the same layout in one ZIP file.

use std::fs::{self, File};
use std::io::{BufReader, Read, Seek, Write};
use std::path::{Path, PathBuf};

use byteorder::{LittleEndian, ReadBytesExt, WriteBytesExt};
use scancraft_core::Transform;
use serde::{Deserialize, Serialize};

use crate::{fsutil, IoError};

/// Extension of the project file (form A), without the dot.
pub const PROJECT_EXTENSION: &str = "scancraft";
/// Extension of a project bundle (form B), without the dot.
pub const BUNDLE_EXTENSION: &str = "scancraftz";
/// The project file of folders saved before the `.scancraft` file existed.
pub const LEGACY_PROJECT_FILE: &str = "project.json";
pub const FORMAT_VERSION: u32 = 1;
/// The format number written into a legacy `project.json` that now only points at the
/// `.scancraft` file: higher than any format the older versions read, so they refuse it.
pub const MOVED_STUB_FORMAT: u32 = 2;
/// Key of the stub naming the project file that replaced it.
const MOVED_TO_KEY: &str = "moved_to";
const KEYFRAMES_MAGIC: &[u8; 4] = b"SCKF";
const KEYFRAMES_VERSION: u32 = 1;
const VIEWS_MAGIC: &[u8; 4] = b"SCVW";
const VIEWS_VERSION: u32 = 1;
/// Magic of `places.bin` and its version.
const PLACES_MAGIC: &[u8; 4] = b"SCPL";
const PLACES_VERSION: u32 = 1;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProjectFile {
    pub format: u32,
    pub name: String,
    /// The pass that defines the project frame.
    pub reference_pass: Option<u32>,
    pub next_pass_id: u32,
    pub passes: Vec<PassRecord>,
    #[serde(default)]
    pub outputs: Vec<OutputRecord>,
    /// Application settings worth restoring (free-form).
    #[serde(default)]
    pub settings: serde_json::Value,
    /// Free-text notes about the project ("metal part, scanning spray, 2026-11-28"), edited in
    /// the Save card. Older versions keep it as an unknown field.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub notes: String,
    /// The merged model's Plane Cut (project frame), if it was cut. Older versions keep it as an
    /// unknown field.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub merged_table_cut: Option<TableCutRecord>,
    /// Fields this version does not know (written by a later one), kept as they are: a save
    /// writes them back ([`save_project`]).
    #[serde(flatten)]
    pub other: serde_json::Map<String, serde_json::Value>,
}

/// Key in [`ProjectFile::other`] with the ids of passes deleted from the project. Their folders stay
/// on disk (a delete can be undone after a save); this tells them from a pass recorded but never
/// saved, and a bundle leaves them out. Older versions keep it as an unknown field.
pub const DELETED_PASSES_FIELD: &str = "deleted_passes";

impl ProjectFile {
    /// The passes deleted from the project ([`DELETED_PASSES_FIELD`]) that it does not have again.
    pub fn deleted_passes(&self) -> Vec<u32> {
        let ids = self.other.get(DELETED_PASSES_FIELD).and_then(|v| v.as_array()).into_iter().flatten().filter_map(|v| v.as_u64().and_then(|n| u32::try_from(n).ok()));
        ids.filter(|id| !self.passes.iter().any(|p| p.id == *id)).collect()
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PassRecord {
    pub id: u32,
    pub name: String,
    /// Scan mode and settings the pass was captured with.
    #[serde(default)]
    pub scan_config: serde_json::Value,
    /// Device (and calibration) snapshot.
    #[serde(default)]
    pub device: serde_json::Value,
    #[serde(default)]
    pub frames: u64,
    /// project <- pass.
    pub transform: Transform,
    pub alignment: AlignmentRecord,
    pub weight: f32,
    pub included: bool,
    #[serde(default = "yes")]
    pub visible: bool,
    /// How the pass was started relative to the previous ones: "moved" or "same_position".
    #[serde(default)]
    pub start: String,
    /// Keyframe file, relative to the project folder.
    pub keyframes: String,
    /// Raw sensor recording, if one was kept (relative or absolute).
    #[serde(default)]
    pub raw_recording: Option<String>,
    /// The pass's Plane Cut (pass frame): what was below it is gone, and object isolation takes
    /// it as the table. Older versions keep it as an unknown field.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub table_cut: Option<TableCutRecord>,
    /// Fields of the pass this version does not know, kept as they are (see
    /// [`ProjectFile::other`]).
    #[serde(flatten)]
    pub other: serde_json::Map<String, serde_json::Value>,
}

fn yes() -> bool {
    true
}

/// A Plane Cut as saved: everything with `normal . p + d < margin_mm` was deleted; `centre` is
/// the footprint centre of the scan before the cut (isolation prefers pieces near it).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TableCutRecord {
    /// Unit normal towards the kept side.
    pub normal: [f32; 3],
    pub d: f32,
    pub margin_mm: f32,
    pub centre: [f32; 3],
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct AlignmentRecord {
    /// "reference", "aligned" or "unaligned".
    pub status: String,
    /// "reference", "auto", "point_pairs", "markers", "same_position", "refined".
    #[serde(default)]
    pub method: Option<String>,
    #[serde(default)]
    pub overlap: Option<f32>,
    #[serde(default)]
    pub rmse_mm: Option<f32>,
    #[serde(default)]
    pub visibility_conflict: Option<f32>,
    /// The rest of the alignment's quality (all optional: older projects lack them and older
    /// versions of the app ignore them).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inliers: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub below_support: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub slide_mm: Option<f32>,
    /// The aligner found the placement weakly held: a rim-only overlap lets it slide, so the fit
    /// is a point in a flat valley and is never Good. Set only by Align All (and the real-data
    /// harness), which is why it is not part of `Quality`'s measured numbers.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub weak: Option<bool>,
    /// A placement by hand whose two scans scatter by this much about each other, mm: they may show
    /// different faces. Never Good. `weak` is then set too, for versions that do not know this field.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub faces_differ_mm: Option<f32>,
    /// A pass turned over by hand that has too little in common with the others to tell the faces
    /// apart. Never Good; `weak` is set as above.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub faces_unseen: Option<bool>,
    /// The two faces of a wall found by the alignment, when it found them.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shell: Option<ShellRecord>,
}

/// Facing-apart surfaces measured by an alignment (`scancraft_align::quality::Shell`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ShellRecord {
    pub pairs: u64,
    pub fraction: f32,
    pub offset_mm: f32,
    pub iqr_mm: f32,
    pub piercing: f32,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OutputRecord {
    /// "merged", "cleaned" or "mesh".
    pub kind: String,
    /// File relative to the project folder.
    pub file: String,
    #[serde(default)]
    pub points: usize,
    /// Passes it was computed from.
    #[serde(default)]
    pub passes: Vec<u32>,
}

/// One keyframe as stored in `keyframes.bin`: pose (pass <- sensor), fit, and sensor-frame points
/// with normals quantised to `i8`.
#[derive(Debug, Clone, PartialEq)]
pub struct KeyframeRecord {
    pub id: u64,
    pub rotation: [f32; 4],
    pub translation: [f32; 3],
    pub rmse_mm: f32,
    pub visibility_conflict: f32,
    pub new_points: u64,
    pub discarded: bool,
    /// Whether the frame is also a keyframe (re-location, seed views). Pose-led passes store
    /// every fused frame; readers that predate this flag saw them all as keyframes.
    pub keyframe: bool,
    pub imu: Option<[f32; 4]>,
    pub centroid: [f32; 3],
    pub points: Vec<([f32; 3], [i8; 3])>,
}

/// Keyframes of each pass, by pass id.
pub type PassKeyframes = Vec<(u32, Vec<KeyframeRecord>)>;

/// One keyframe as written to `keyframes.bin`, borrowed so a save can stream it without copying
/// its points ([`KeyframesWriter`]); [`KeyframeRecord`] converts into it.
#[derive(Debug, Clone, Copy)]
pub struct KeyframeRecordRef<'a> {
    pub id: u64,
    pub rotation: [f32; 4],
    pub translation: [f32; 3],
    pub rmse_mm: f32,
    pub visibility_conflict: f32,
    pub new_points: u64,
    pub discarded: bool,
    /// Whether the frame is also a keyframe (the same flag bit as [`KeyframeRecord::keyframe`]).
    pub keyframe: bool,
    pub imu: Option<[f32; 4]>,
    pub centroid: [f32; 3],
    pub points: &'a [([f32; 3], [i8; 3])],
}

impl<'a> From<&'a KeyframeRecord> for KeyframeRecordRef<'a> {
    fn from(k: &'a KeyframeRecord) -> Self {
        Self {
            id: k.id,
            rotation: k.rotation,
            translation: k.translation,
            rmse_mm: k.rmse_mm,
            visibility_conflict: k.visibility_conflict,
            new_points: k.new_points,
            discarded: k.discarded,
            keyframe: k.keyframe,
            imu: k.imu,
            centroid: k.centroid,
            points: &k.points,
        }
    }
}

/// A keyframe's quantised free-space view stored in `pass-<id>/views.bin`.
#[derive(Debug, Clone, PartialEq)]
pub struct FreeSpaceViewRecord {
    pub width: u32,
    pub height: u32,
    pub fx: f32,
    pub fy: f32,
    pub cx: f32,
    pub cy: f32,
    pub scale_mm: f32,
    pub near_u16: Vec<u16>,
}

/// Optional per-keyframe rebuild data (`pass-<id>/views.bin`): free-space view + coarser
/// registration sample stored with each keyframe so a reopened pass carves and registers identically.
#[derive(Debug, Clone, PartialEq)]
pub struct KeyframeViewRecord {
    pub keyframe_id: u64,
    pub view: Option<FreeSpaceViewRecord>,
    pub registration: Vec<([f32; 3], [i8; 3])>,
    pub coarse_voxels: Option<i32>,
}

/// A free-space view as written to `views.bin`, borrowed ([`KeyframeViewsWriter`]).
#[derive(Debug, Clone, Copy)]
pub struct FreeSpaceViewRecordRef<'a> {
    pub width: u32,
    pub height: u32,
    pub fx: f32,
    pub fy: f32,
    pub cx: f32,
    pub cy: f32,
    pub scale_mm: f32,
    pub near_u16: &'a [u16],
}

impl<'a> From<&'a FreeSpaceViewRecord> for FreeSpaceViewRecordRef<'a> {
    fn from(v: &'a FreeSpaceViewRecord) -> Self {
        Self { width: v.width, height: v.height, fx: v.fx, fy: v.fy, cx: v.cx, cy: v.cy, scale_mm: v.scale_mm, near_u16: &v.near_u16 }
    }
}

/// One entry of `views.bin`, borrowed so a save can stream it without copying the view and the
/// registration sample ([`KeyframeViewsWriter`]).
#[derive(Debug, Clone, Copy)]
pub struct KeyframeViewRecordRef<'a> {
    pub keyframe_id: u64,
    pub view: Option<FreeSpaceViewRecordRef<'a>>,
    pub registration: &'a [([f32; 3], [i8; 3])],
    pub coarse_voxels: Option<i32>,
}

impl<'a> From<&'a KeyframeViewRecord> for KeyframeViewRecordRef<'a> {
    fn from(v: &'a KeyframeViewRecord) -> Self {
        Self { keyframe_id: v.keyframe_id, view: v.view.as_ref().map(Into::into), registration: &v.registration, coarse_voxels: v.coarse_voxels }
    }
}

pub fn pass_dir(id: u32) -> String {
    format!("pass-{id}")
}

/// The keyframe file of a pass, relative to the project folder.
pub fn keyframes_path(id: u32) -> String {
    format!("{}/keyframes.bin", pass_dir(id))
}

/// Optional free-space view and registration sample file of a pass, relative to the project folder.
pub fn views_path(id: u32) -> String {
    format!("{}/views.bin", pass_dir(id))
}

/// What Continue Pass finds the scanner's place on in a pass whose own frames cannot say it, relative to
/// the project folder. Optional: only a Cross Lines pass tracked on the dot pattern has it, and versions
/// that do not know it ignore it.
pub fn places_path(id: u32) -> String {
    format!("{}/places.bin", pass_dir(id))
}

pub fn picture_views_path(id: u32) -> String {
    format!("{}/picture_views.bin", pass_dir(id))
}

/// A pass's marker map file, relative to the project folder. Optional: a pass without markers has
/// none, and versions that do not know it ignore it.
pub fn markers_path(id: u32) -> String {
    format!("{}/markers.json", pass_dir(id))
}

/// An imported pass's surface file, relative to the project folder.
pub fn surface_path(id: u32) -> String {
    format!("{}/surface.ply", pass_dir(id))
}

/// A cleaned pass's surface file, relative to the project folder.
pub fn cleaned_path(id: u32) -> String {
    format!("{}/cleaned.ply", pass_dir(id))
}

/// The observation counts of a cleaned pass's points (one little-endian u32 per point, in order).
pub fn cleaned_counts_path(id: u32) -> String {
    format!("{}/cleaned_observations.bin", pass_dir(id))
}

/// A pass's saved object labels, relative to the project folder.
pub fn object_labels_path(id: u32) -> String {
    format!("{}/object.bin", pass_dir(id))
}

/// The folder of a pass's colour keyframes (`view-<index>.jpg` and the manifest), relative to the
/// project folder.
pub fn rgb_dir(id: u32) -> String {
    format!("{}/rgb", pass_dir(id))
}

/// The manifest of a pass's colour keyframes (a JSON array, one entry per JPEG).
pub fn rgb_manifest_path(id: u32) -> String {
    format!("{}/keyframes.json", rgb_dir(id))
}

/// The raw recording of a pass when it is kept inside the project folder.
pub fn raw_path(id: u32) -> String {
    format!("{}/raw.bin", pass_dir(id))
}

/// Optional binary log of live AI masks and prompts for a pass (`pass-<id>/live_mask.bin`).
pub fn live_mask_path(id: u32) -> String {
    format!("{}/live_mask.bin", pass_dir(id))
}

const MARKERS_VERSION: u32 = 1;

/// One marker sticker of a pass's marker map, in the pass frame (mm).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MarkerRecord {
    pub centre: [f32; 3],
    /// Unit normal out of the surface, when the source gives one (Revo's marker file does, the
    /// tracker's map does not).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub normal: Option<[f32; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub radius_mm: Option<f32>,
}

impl MarkerRecord {
    /// The record as it can be stored: `None` when the centre is not finite, a non-finite normal
    /// or radius left out. JSON has no NaN or infinity (serde_json writes them as `null`).
    pub fn finite(self) -> Option<Self> {
        self.centre.iter().all(|v| v.is_finite()).then(|| MarkerRecord {
            centre: self.centre,
            normal: self.normal.filter(|n| n.iter().all(|v| v.is_finite())),
            radius_mm: self.radius_mm.filter(|r| r.is_finite()),
        })
    }
}

#[derive(Serialize)]
struct MarkersFile {
    format: u32,
    markers: Vec<MarkerRecord>,
}

/// What is read back: the entries one by one, so one damaged entry does not lose the others.
#[derive(Deserialize)]
struct MarkersFileIn {
    format: u32,
    markers: Vec<serde_json::Value>,
}

/// Writes a marker map; entries with a non-finite centre are left out (see [`MarkerRecord::finite`]).
pub fn write_markers(path: &Path, markers: &[MarkerRecord]) -> Result<(), IoError> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)?;
    }
    let markers = markers.iter().filter_map(|m| m.finite()).collect();
    let json = serde_json::to_string_pretty(&MarkersFile { format: MARKERS_VERSION, markers }).map_err(|e| IoError::Parse(e.to_string()))?;
    fsutil::atomic_write(path, json.as_bytes())
}

/// Reads a marker map. An entry that cannot be read (for example a `null` coordinate) or has a
/// non-finite centre is dropped, and the other entries are kept.
pub fn read_markers(path: &Path) -> Result<Vec<MarkerRecord>, IoError> {
    let text = fs::read_to_string(path)?;
    let file: MarkersFileIn = serde_json::from_str(&text).map_err(|e| IoError::Parse(format!("{}: {e}", path.display())))?;
    if file.format > MARKERS_VERSION {
        return Err(IoError::Unsupported(format!("{}: marker map format {}", path.display(), file.format)));
    }
    let total = file.markers.len();
    let markers: Vec<MarkerRecord> = file.markers.into_iter().filter_map(|v| serde_json::from_value::<MarkerRecord>(v).ok()?.finite()).collect();
    if markers.len() < total {
        log::warn!("{}: {} of {total} markers could not be read and are left out", path.display(), total - markers.len());
    }
    Ok(markers)
}

/// Writes a keyframe file (through a temporary file renamed over `path`).
pub fn write_keyframes(path: &Path, keyframes: &[KeyframeRecord]) -> Result<(), IoError> {
    fsutil::atomic_write_with(path, |w| write_keyframes_to(w, keyframes))
}

/// The bytes of one keyframe record, as [`write_keyframes_to`] writes them.
fn write_keyframe_record(w: &mut impl Write, k: &KeyframeRecordRef) -> Result<(), IoError> {
    w.write_u64::<LittleEndian>(k.id)?;
    for v in k.rotation.iter().chain(&k.translation) {
        w.write_f32::<LittleEndian>(*v)?;
    }
    w.write_f32::<LittleEndian>(k.rmse_mm)?;
    w.write_f32::<LittleEndian>(k.visibility_conflict)?;
    w.write_u64::<LittleEndian>(k.new_points)?;
    // Bit 2 set: a stored fused frame that is not a keyframe. Zero for old files and dense
    // depth passes, so readers that do not know the bit keep treating every frame as one.
    w.write_u8(k.discarded as u8 | (k.imu.is_some() as u8) << 1 | (!k.keyframe as u8) << 2)?;
    for v in k.imu.unwrap_or([0.0, 0.0, 0.0, 1.0]).iter().chain(&k.centroid) {
        w.write_f32::<LittleEndian>(*v)?;
    }
    w.write_u64::<LittleEndian>(k.points.len() as u64)?;
    for (p, n) in k.points {
        for v in p {
            w.write_f32::<LittleEndian>(*v)?;
        }
        for v in n {
            w.write_i8(*v)?;
        }
    }
    Ok(())
}

fn write_keyframes_to(w: &mut impl Write, keyframes: &[KeyframeRecord]) -> Result<(), IoError> {
    w.write_all(KEYFRAMES_MAGIC)?;
    w.write_u32::<LittleEndian>(KEYFRAMES_VERSION)?;
    w.write_u64::<LittleEndian>(keyframes.len() as u64)?;
    for k in keyframes {
        write_keyframe_record(w, &k.into())?;
    }
    Ok(())
}

/// A `keyframes.bin` written one record at a time, straight from the data a save holds (no copy of
/// the points in between): the same bytes [`write_keyframes`] writes for the same records. The
/// header carries the record count, so it is given at [`create`](Self::create); the file goes
/// through its temporary file, as [`write_keyframes`] does.
pub struct KeyframesWriter {
    file: fsutil::AtomicFile,
}

impl KeyframesWriter {
    /// Starts the file at `path` with the header for `count` records.
    pub fn create(path: &Path, count: u64) -> Result<Self, IoError> {
        let mut file = fsutil::AtomicFile::create(path)?;
        {
            let w = file.writer();
            w.write_all(KEYFRAMES_MAGIC)?;
            w.write_u32::<LittleEndian>(KEYFRAMES_VERSION)?;
            w.write_u64::<LittleEndian>(count)?;
        }
        Ok(Self { file })
    }

    /// Appends one record.
    pub fn write_record(&mut self, k: &KeyframeRecordRef) -> Result<(), IoError> {
        write_keyframe_record(self.file.writer(), k)
    }

    /// Flushes the file and puts it in place.
    pub fn finish(self) -> Result<(), IoError> {
        self.file.finish()
    }
}

pub fn read_keyframes(path: &Path) -> Result<Vec<KeyframeRecord>, IoError> {
    let mut r = BufReader::new(File::open(path)?);
    let mut magic = [0u8; 4];
    r.read_exact(&mut magic)?;
    if &magic != KEYFRAMES_MAGIC {
        return Err(IoError::Parse(format!("{} is not a keyframe file", path.display())));
    }
    let version = r.read_u32::<LittleEndian>()?;
    if version != KEYFRAMES_VERSION {
        return Err(IoError::Parse(format!("unsupported keyframe file version {version}")));
    }
    let count = r.read_u64::<LittleEndian>()?;
    let mut out = Vec::with_capacity(count.min(1 << 20) as usize);
    for _ in 0..count {
        out.push(read_keyframe_record(&mut r)?);
    }
    Ok(out)
}

/// One record as [`write_keyframe_record`] writes it.
fn read_keyframe_record(r: &mut BufReader<File>) -> Result<KeyframeRecord, IoError> {
    let f = |r: &mut BufReader<File>, n: usize| -> Result<Vec<f32>, IoError> { (0..n).map(|_| r.read_f32::<LittleEndian>().map_err(IoError::from)).collect() };
    let id = r.read_u64::<LittleEndian>()?;
    let pose = f(r, 7)?;
    let rmse_mm = r.read_f32::<LittleEndian>()?;
    let visibility_conflict = r.read_f32::<LittleEndian>()?;
    let new_points = r.read_u64::<LittleEndian>()?;
    let flags = r.read_u8()?;
    let rest = f(r, 7)?;
    let n = r.read_u64::<LittleEndian>()? as usize;
    let mut points = Vec::with_capacity(n.min(1 << 24));
    for _ in 0..n {
        let p = [r.read_f32::<LittleEndian>()?, r.read_f32::<LittleEndian>()?, r.read_f32::<LittleEndian>()?];
        let q = [r.read_i8()?, r.read_i8()?, r.read_i8()?];
        points.push((p, q));
    }
    Ok(KeyframeRecord {
        id,
        rotation: [pose[0], pose[1], pose[2], pose[3]],
        translation: [pose[4], pose[5], pose[6]],
        rmse_mm,
        visibility_conflict,
        new_points,
        discarded: flags & 1 != 0,
        keyframe: flags & 4 == 0,
        imu: (flags & 2 != 0).then(|| [rest[0], rest[1], rest[2], rest[3]]),
        centroid: [rest[4], rest[5], rest[6]],
        points,
    })
}

/// The keyframe file of a pass without keyframes (what a bundle stores when its keyframes were
/// left out, [`crate::bundle`]).
pub fn empty_keyframes() -> Vec<u8> {
    let mut out = Vec::new();
    write_keyframes_to(&mut out, &[]).expect("writing to a Vec cannot fail");
    out
}

/// Writes optional per-keyframe free-space views and registration samples (`pass-<id>/views.bin`).
pub fn write_keyframe_views(path: &Path, views: &[KeyframeViewRecord]) -> Result<(), IoError> {
    fsutil::atomic_write_with(path, |w| write_keyframe_views_to(w, views))
}

/// The bytes of one `views.bin` entry, as [`write_keyframe_views_to`] writes them.
fn write_keyframe_view_record(w: &mut impl Write, entry: &KeyframeViewRecordRef) -> Result<(), IoError> {
    w.write_u64::<LittleEndian>(entry.keyframe_id)?;
    match &entry.view {
        Some(v) => {
            let cells = (v.width as usize).checked_mul(v.height as usize).ok_or_else(|| IoError::Parse("view dimensions overflow".into()))?;
            if v.near_u16.len() != cells {
                return Err(IoError::Parse(format!("keyframe {}: free-space view length {} != {}x{}", entry.keyframe_id, v.near_u16.len(), v.width, v.height)));
            }
            w.write_u8(1)?;
            w.write_u32::<LittleEndian>(v.width)?;
            w.write_u32::<LittleEndian>(v.height)?;
            for f in [v.fx, v.fy, v.cx, v.cy, v.scale_mm] {
                w.write_f32::<LittleEndian>(f)?;
            }
            for &raw in v.near_u16 {
                w.write_u16::<LittleEndian>(raw)?;
            }
        }
        None => w.write_u8(0)?,
    }
    w.write_u64::<LittleEndian>(entry.registration.len() as u64)?;
    for (p, n) in entry.registration {
        for f in p {
            w.write_f32::<LittleEndian>(*f)?;
        }
        for b in n {
            w.write_i8(*b)?;
        }
    }
    w.write_i32::<LittleEndian>(entry.coarse_voxels.unwrap_or(0))?;
    Ok(())
}

fn write_keyframe_views_to(w: &mut impl Write, views: &[KeyframeViewRecord]) -> Result<(), IoError> {
    w.write_all(VIEWS_MAGIC)?;
    w.write_u32::<LittleEndian>(VIEWS_VERSION)?;
    w.write_u64::<LittleEndian>(views.len() as u64)?;
    for entry in views {
        write_keyframe_view_record(w, &entry.into())?;
    }
    Ok(())
}

/// A `views.bin` written one entry at a time ([`KeyframesWriter`] for the keyframe file): the same
/// bytes [`write_keyframe_views`] writes for the same entries.
pub struct KeyframeViewsWriter {
    file: fsutil::AtomicFile,
}

impl KeyframeViewsWriter {
    /// Starts the file at `path` with the header for `count` entries.
    pub fn create(path: &Path, count: u64) -> Result<Self, IoError> {
        let mut file = fsutil::AtomicFile::create(path)?;
        {
            let w = file.writer();
            w.write_all(VIEWS_MAGIC)?;
            w.write_u32::<LittleEndian>(VIEWS_VERSION)?;
            w.write_u64::<LittleEndian>(count)?;
        }
        Ok(Self { file })
    }

    /// Appends one entry.
    pub fn write_record(&mut self, v: &KeyframeViewRecordRef) -> Result<(), IoError> {
        write_keyframe_view_record(self.file.writer(), v)
    }

    /// Flushes the file and puts it in place.
    pub fn finish(self) -> Result<(), IoError> {
        self.file.finish()
    }
}

/// The widest coarse support cell (in fusion voxels) read from a project; the tracker's default is 4
/// and it widens with the focal length and depth, a few at most.
pub const MAX_COARSE_VOXELS: i32 = 64;

/// Reads optional per-keyframe free-space views and registration samples (`pass-<id>/views.bin`).
///
/// Counts read from the file are checked against the bytes left before anything is allocated
/// for them, and the coarse-cell width is limited to [`MAX_COARSE_VOXELS`], so a damaged or
/// hostile file cannot make the reader allocate gigabytes or the tracker build absurd cells.
pub fn read_keyframe_views(path: &Path) -> Result<Vec<KeyframeViewRecord>, IoError> {
    let file = File::open(path)?;
    let total = file.metadata()?.len();
    let mut r = BufReader::new(file);
    let mut magic = [0u8; 4];
    r.read_exact(&mut magic)?;
    if &magic != VIEWS_MAGIC {
        return Err(IoError::Parse(format!("{} is not a keyframe views file", path.display())));
    }
    let version = r.read_u32::<LittleEndian>()?;
    if version != VIEWS_VERSION {
        return Err(IoError::Parse(format!("unsupported keyframe views version {version}")));
    }
    let count = r.read_u64::<LittleEndian>()?;
    if count > 1_000_000 {
        return Err(IoError::Parse(format!("implausible view record count {count}")));
    }
    // Smallest record: id (8), no view (1), no registration (8), coarse width (4).
    check_left(&mut r, total, "view record count", count, 21)?;
    let mut out = Vec::with_capacity(count as usize);
    for _ in 0..count {
        out.push(read_keyframe_view_record(&mut r, total)?);
    }
    Ok(out)
}

/// Refuses a count read from a file of `total` bytes when its entries of `size` bytes cannot be left in it.
fn check_left(r: &mut BufReader<File>, total: u64, what: &str, n: u64, size: u64) -> Result<(), IoError> {
    let (need, have) = (n.saturating_mul(size), total.saturating_sub(r.stream_position().unwrap_or(total)));
    if need > have { Err(IoError::Truncated(format!("{what} {n} needs {need} bytes, the file has {have} left"))) } else { Ok(()) }
}

/// One entry as [`write_keyframe_view_record`] writes it, from a file of `total` bytes.
fn read_keyframe_view_record(r: &mut BufReader<File>, total: u64) -> Result<KeyframeViewRecord, IoError> {
    let keyframe_id = r.read_u64::<LittleEndian>()?;
    let has_view = r.read_u8()?;
    let view = match has_view {
        0 => None,
        1 => {
            let width = r.read_u32::<LittleEndian>()?;
            let height = r.read_u32::<LittleEndian>()?;
            let cells = (width as usize).checked_mul(height as usize).filter(|&c| c <= 16_000_000).ok_or_else(|| IoError::Parse("implausible free-space view dimensions".into()))?;
            let fx = r.read_f32::<LittleEndian>()?;
            let fy = r.read_f32::<LittleEndian>()?;
            let cx = r.read_f32::<LittleEndian>()?;
            let cy = r.read_f32::<LittleEndian>()?;
            let scale_mm = r.read_f32::<LittleEndian>()?;
            check_left(r, total, "free-space view cells", cells as u64, 2)?;
            let mut near_u16 = Vec::with_capacity(cells);
            for _ in 0..cells {
                near_u16.push(r.read_u16::<LittleEndian>()?);
            }
            Some(FreeSpaceViewRecord { width, height, fx, fy, cx, cy, scale_mm, near_u16 })
        }
        other => return Err(IoError::Parse(format!("invalid free-space view flag {other}"))),
    };
    let reg_n = r.read_u64::<LittleEndian>()?;
    if reg_n > 16_000_000 {
        return Err(IoError::Parse(format!("implausible registration sample size {reg_n}")));
    }
    check_left(r, total, "registration sample size", reg_n, 15)?;
    let mut registration = Vec::with_capacity(reg_n as usize);
    for _ in 0..reg_n {
        let p = [r.read_f32::<LittleEndian>()?, r.read_f32::<LittleEndian>()?, r.read_f32::<LittleEndian>()?];
        let n = [r.read_i8()?, r.read_i8()?, r.read_i8()?];
        registration.push((p, n));
    }
    let cv = r.read_i32::<LittleEndian>()?;
    let coarse_voxels = (cv > 0).then(|| cv.min(MAX_COARSE_VOXELS));
    Ok(KeyframeViewRecord { keyframe_id, view, registration, coarse_voxels })
}

/// A feature of a place frame's colour picture: pixel, point (mm, in the frame's own), descriptor.
pub type PlaceFeatureRecord = ([u16; 2], [f32; 3], [u64; 4]);

/// One frame Continue Pass finds its place on (`pass-<id>/places.bin`).
#[derive(Debug, Clone, PartialEq)]
pub struct PlaceFrameRecord {
    /// The pass's stored frame it goes with.
    pub stored: u64,
    /// The frame, in the pass's frame, without points.
    pub frame: KeyframeRecord,
    pub view: KeyframeViewRecord,
    pub picture: Vec<PlaceFeatureRecord>,
}

/// [`PlaceFrameRecord`] to write, without copying the frame.
pub struct PlaceFrameRef<'a> {
    pub stored: u64,
    pub frame: KeyframeRecordRef<'a>,
    pub view: KeyframeViewRecordRef<'a>,
    pub picture: Vec<PlaceFeatureRecord>,
}

/// Writes `pass-<id>/places.bin`. `key` says for which stored frames the places hold: a reader that finds
/// others in `keyframes.bin` (an older version, which does not know this file, has moved the pass or added to
/// it) must not use them.
pub fn write_places(path: &Path, key: u64, places: &[PlaceFrameRef<'_>]) -> Result<(), IoError> {
    fsutil::atomic_write_with(path, |w| {
        w.write_all(PLACES_MAGIC)?;
        w.write_u32::<LittleEndian>(PLACES_VERSION)?;
        w.write_u64::<LittleEndian>(key)?;
        w.write_u64::<LittleEndian>(places.len() as u64)?;
        for p in places {
            w.write_u64::<LittleEndian>(p.stored)?;
            write_keyframe_record(w, &p.frame)?;
            write_keyframe_view_record(w, &p.view)?;
            w.write_u32::<LittleEndian>(p.picture.len() as u32)?;
            for (pixel, point, descriptor) in &p.picture {
                for v in pixel {
                    w.write_u16::<LittleEndian>(*v)?;
                }
                for v in point {
                    w.write_f32::<LittleEndian>(*v)?;
                }
                for v in descriptor {
                    w.write_u64::<LittleEndian>(*v)?;
                }
            }
        }
        Ok(())
    })
}

/// Reads `pass-<id>/places.bin`: its key and frames ([`write_places`]).
pub fn read_places(path: &Path) -> Result<(u64, Vec<PlaceFrameRecord>), IoError> {
    let file = File::open(path)?;
    let total = file.metadata()?.len();
    let mut r = BufReader::new(file);
    let mut magic = [0u8; 4];
    r.read_exact(&mut magic)?;
    if &magic != PLACES_MAGIC {
        return Err(IoError::Parse(format!("{} is not a place file", path.display())));
    }
    let version = r.read_u32::<LittleEndian>()?;
    if version != PLACES_VERSION {
        return Err(IoError::Parse(format!("unsupported place file version {version}")));
    }
    let key = r.read_u64::<LittleEndian>()?;
    let count = r.read_u64::<LittleEndian>()?;
    // Smallest record: id (8), frame without points (93), view (21), no features (4).
    check_left(&mut r, total, "place count", count, 126)?;
    let mut out = Vec::with_capacity(count as usize);
    for _ in 0..count {
        let stored = r.read_u64::<LittleEndian>()?;
        let frame = read_keyframe_record(&mut r)?;
        let view = read_keyframe_view_record(&mut r, total)?;
        let n = r.read_u32::<LittleEndian>()?;
        check_left(&mut r, total, "feature count", n as u64, 48)?;
        let mut picture = Vec::with_capacity(n as usize);
        for _ in 0..n {
            let pixel = [r.read_u16::<LittleEndian>()?, r.read_u16::<LittleEndian>()?];
            let point = [r.read_f32::<LittleEndian>()?, r.read_f32::<LittleEndian>()?, r.read_f32::<LittleEndian>()?];
            let mut descriptor = [0u64; 4];
            for v in &mut descriptor {
                *v = r.read_u64::<LittleEndian>()?;
            }
            picture.push((pixel, point, descriptor));
        }
        out.push(PlaceFrameRecord { stored, frame, view, picture });
    }
    Ok((key, out))
}

/// Magic of `picture_views.bin` and its version.
const PICTURE_VIEWS_MAGIC: &[u8; 4] = b"SCPV";
const PICTURE_VIEWS_VERSION: u32 = 1;

/// One small picture the picture search compares with (`pass-<id>/picture_views.bin`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PictureViewRecord {
    /// The id of the stored frame it belongs to, and a mark of that frame's points.
    pub frame: u64,
    pub mark: u64,
    /// Pixel (1/64) and point (1/32 mm, scanner frame) of each corner.
    pub corners: Vec<([u16; 2], [i16; 3])>,
    pub jpeg: Vec<u8>,
    /// Bytes of a record after those known here (a later version's), kept.
    pub extra: Vec<u8>,
}

#[derive(Debug, Clone, Copy)]
pub struct PictureViewRecordRef<'a> {
    pub frame: u64,
    pub mark: u64,
    pub corners: &'a [([u16; 2], [i16; 3])],
    pub jpeg: &'a [u8],
    pub extra: &'a [u8],
}

/// Writes `pass-<id>/picture_views.bin`. Each record starts with its length.
pub fn write_picture_views(path: &Path, views: &[PictureViewRecordRef<'_>]) -> Result<(), IoError> {
    fsutil::atomic_write_with(path, |w| {
        w.write_all(PICTURE_VIEWS_MAGIC)?;
        w.write_u32::<LittleEndian>(PICTURE_VIEWS_VERSION)?;
        w.write_u64::<LittleEndian>(views.len() as u64)?;
        for v in views {
            let length = 8 + 8 + 2 + 10 * v.corners.len() + 4 + v.jpeg.len() + v.extra.len();
            w.write_u32::<LittleEndian>(length as u32)?;
            w.write_u64::<LittleEndian>(v.frame)?;
            w.write_u64::<LittleEndian>(v.mark)?;
            w.write_u16::<LittleEndian>(v.corners.len() as u16)?;
            for (pixel, point) in v.corners {
                for c in pixel {
                    w.write_u16::<LittleEndian>(*c)?;
                }
                for c in point {
                    w.write_i16::<LittleEndian>(*c)?;
                }
            }
            w.write_u32::<LittleEndian>(v.jpeg.len() as u32)?;
            w.write_all(v.jpeg)?;
            w.write_all(v.extra)?;
        }
        Ok(())
    })
}

/// Reads `pass-<id>/picture_views.bin` ([`write_picture_views`]).
pub fn read_picture_views(path: &Path) -> Result<Vec<PictureViewRecord>, IoError> {
    let file = File::open(path)?;
    let total = file.metadata()?.len();
    let mut r = BufReader::new(file);
    let mut magic = [0u8; 4];
    r.read_exact(&mut magic)?;
    if &magic != PICTURE_VIEWS_MAGIC {
        return Err(IoError::Parse(format!("{} is not a picture view file", path.display())));
    }
    let version = r.read_u32::<LittleEndian>()?;
    if version != PICTURE_VIEWS_VERSION {
        return Err(IoError::Parse(format!("unsupported picture view file version {version}")));
    }
    let count = r.read_u64::<LittleEndian>()?;
    // Smallest record: length (4), frame and mark (16), no corners (2), no picture (4).
    check_left(&mut r, total, "view count", count, 26)?;
    let mut out = Vec::with_capacity(count as usize);
    for _ in 0..count {
        let length = r.read_u32::<LittleEndian>()?;
        check_left(&mut r, total, "view length", length as u64, 1)?;
        let mut record = vec![0u8; length as usize];
        r.read_exact(&mut record)?;
        let mut r = record.as_slice();
        let frame = r.read_u64::<LittleEndian>()?;
        let mark = r.read_u64::<LittleEndian>()?;
        let n = r.read_u16::<LittleEndian>()?;
        let mut corners = Vec::with_capacity(n as usize);
        for _ in 0..n {
            let pixel = [r.read_u16::<LittleEndian>()?, r.read_u16::<LittleEndian>()?];
            let point = [r.read_i16::<LittleEndian>()?, r.read_i16::<LittleEndian>()?, r.read_i16::<LittleEndian>()?];
            corners.push((pixel, point));
        }
        let size = r.read_u32::<LittleEndian>()? as usize;
        if size > r.len() {
            return Err(IoError::Parse(format!("{}: a picture is longer than its record", path.display())));
        }
        let (jpeg, extra) = r.split_at(size);
        out.push(PictureViewRecord { frame, mark, corners, jpeg: jpeg.to_vec(), extra: extra.to_vec() });
    }
    Ok(out)
}

/// Where a project's description lives ([`locate`]).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ProjectLocation {
    /// The project folder: every path stored in the project is relative to it.
    pub root: PathBuf,
    /// The project file: `<name>.scancraft`, or `project.json` of an older project.
    pub file: PathBuf,
    /// Whether `file` is an older `project.json`.
    pub legacy: bool,
}

/// Whether `path` has the extension `ext` (no dot; ASCII case ignored, as Windows does).
pub fn has_extension(path: &Path, ext: &str) -> bool {
    path.extension().and_then(|e| e.to_str()).is_some_and(|e| e.eq_ignore_ascii_case(ext))
}

/// Whether `path` names a bundle (`.scancraftz`). Bundles are opened through a working folder
/// ([`crate::workdir`]), not with [`load_project`].
pub fn is_bundle(path: &Path) -> bool {
    has_extension(path, BUNDLE_EXTENSION) && path.is_file()
}

/// The `.scancraft` files directly in `dir`, sorted by name.
pub fn project_files_in(dir: &Path) -> Result<Vec<PathBuf>, IoError> {
    let mut out = Vec::new();
    for entry in fs::read_dir(dir)? {
        let entry = entry?;
        let path = entry.path();
        if has_extension(&path, PROJECT_EXTENSION) && entry.file_type()?.is_file() {
            out.push(path);
        }
    }
    out.sort();
    Ok(out)
}

/// What a legacy `project.json` is: a real project, or the stub naming the `.scancraft` file that
/// replaced it (see the module documentation).
fn moved_to(json: &serde_json::Value) -> Option<String> {
    json.get(MOVED_TO_KEY).and_then(|v| v.as_str()).map(str::to_string)
}

/// Finds the project of `path`: a `.scancraft` file, a folder holding exactly one, or an older
/// folder with a `project.json`. A folder with several `.scancraft` files is refused (one project
/// per folder: they would share the pass data). When a folder has both a `.scancraft` file and a
/// real (not moved) `project.json`, the `.scancraft` file is the current one: it is written first
/// on every save, so a `project.json` beside it is at best the state before that save.
pub fn locate(path: &Path) -> Result<ProjectLocation, IoError> {
    if path.is_file() {
        if has_extension(path, PROJECT_EXTENSION) {
            let root = path.parent().filter(|p| !p.as_os_str().is_empty()).unwrap_or(Path::new(".")).to_path_buf();
            return Ok(ProjectLocation { root, file: path.to_path_buf(), legacy: false });
        }
        if has_extension(path, BUNDLE_EXTENSION) {
            return Err(IoError::Unsupported(format!("{} is a bundle: it is opened into a working folder first", path.display())));
        }
        if path.file_name().is_some_and(|n| n.eq_ignore_ascii_case(LEGACY_PROJECT_FILE)) {
            if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
                return locate(parent);
            }
        }
        return Err(IoError::NotAProject(format!("{} is not a ScanCraft project file (.{PROJECT_EXTENSION})", path.display())));
    }
    if !path.is_dir() {
        return Err(IoError::NotAProject(format!("{} does not exist", path.display())));
    }
    let files = project_files_in(path)?;
    let legacy = path.join(LEGACY_PROJECT_FILE);
    match files.as_slice() {
        [file] => {
            if legacy.is_file() && fs::read(&legacy).ok().and_then(|b| serde_json::from_slice::<serde_json::Value>(&b).ok()).is_some_and(|v| moved_to(&v).is_none()) {
                log::warn!("{} also holds an older project.json; {} is used", path.display(), file.display());
            }
            Ok(ProjectLocation { root: path.to_path_buf(), file: file.clone(), legacy: false })
        }
        [] if legacy.is_file() => {
            let json: serde_json::Value = serde_json::from_slice(&fs::read(&legacy)?).map_err(|e| IoError::Parse(format!("{}: {e}", legacy.display())))?;
            match moved_to(&json) {
                Some(name) => Err(IoError::NotAProject(format!("{}: the project file {name} is missing (project.json only says the project moved there)", path.display()))),
                None => Ok(ProjectLocation { root: path.to_path_buf(), file: legacy, legacy: true }),
            }
        }
        [] => Err(IoError::NotAProject(format!("{} holds no ScanCraft project (no .{PROJECT_EXTENSION} file)", path.display()))),
        several => {
            let names: Vec<String> = several.iter().filter_map(|p| p.file_name()).map(|n| n.to_string_lossy().into_owned()).collect();
            Err(IoError::Unsupported(format!(
                "{} holds several project files ({}); a folder holds one project, since they would share its pass data. Move all but one into folders of their own",
                path.display(),
                names.join(", ")
            )))
        }
    }
}

/// The project folder of `path` (see [`locate`]).
pub fn project_root(path: &Path) -> Result<PathBuf, IoError> {
    locate(path).map(|l| l.root)
}

/// A file name (without extension) for a project name: characters Windows does not allow in file
/// names replaced by `_`, trailing dots and spaces removed, reserved device names avoided, at most
/// 100 characters. `None` when nothing usable is left.
pub fn file_stem_for(name: &str) -> Option<String> {
    let cleaned: String = name.chars().map(|c| if c.is_control() || "<>:\"/\\|?*".contains(c) { '_' } else { c }).take(100).collect();
    let cleaned = cleaned.trim().trim_end_matches(['.', ' ']).to_string();
    if cleaned.is_empty() || cleaned.chars().all(|c| c == '_' || c == '.') {
        return None;
    }
    let base = cleaned.split('.').next().unwrap_or_default().to_ascii_uppercase();
    let reserved = ["CON", "PRN", "AUX", "NUL"].contains(&base.as_str()) || ((base.starts_with("COM") || base.starts_with("LPT")) && base.len() == 4 && base.as_bytes()[3].is_ascii_digit());
    Some(if reserved { format!("{cleaned}_") } else { cleaned })
}

/// The project file a save of `dir` writes: the folder's `.scancraft` file when it has one,
/// otherwise `<project name>.scancraft` (or the folder's name, or `Project`). An existing file
/// keeps its name when the project is renamed. Several `.scancraft` files are refused as in
/// [`locate`].
pub fn project_file_for_save(dir: &Path, name: &str) -> Result<PathBuf, IoError> {
    if dir.is_dir() {
        let files = project_files_in(dir)?;
        match files.len() {
            0 => {}
            1 => return Ok(files[0].clone()),
            _ => return locate(dir).map(|l| l.file),
        }
    }
    let stem = file_stem_for(name).or_else(|| dir.file_name().and_then(|n| file_stem_for(&n.to_string_lossy()))).unwrap_or_else(|| "Project".into());
    Ok(dir.join(format!("{stem}.{PROJECT_EXTENSION}")))
}

/// Writes the project file and every pass's keyframes into `dir` (created if needed); returns the
/// project file written ([`project_file_for_save`]). Each file is written to a temporary file and
/// renamed over the old one, and the project file comes last, so an interrupted or failed save
/// leaves the previous project description in place. An older `project.json` in the folder is
/// then replaced by the *moved* stub (module documentation).
///
/// Fields this version does not know are kept: those of `project` itself, and those of the
/// project file being replaced in `dir` that `project` does not set (matched by pass id for the
/// passes' fields), so a caller that builds the project from scratch does not drop what a later
/// version wrote ([`save_project_carrying`] names another project to take them from when `dir`
/// has none yet).
pub fn save_project(dir: &Path, project: &ProjectFile, keyframes: &[(u32, Vec<KeyframeRecord>)]) -> Result<PathBuf, IoError> {
    save_project_carrying(dir, project, keyframes, None)
}

/// [`save_project`]; when `dir` holds no project file yet (Save As into a new place), the unknown
/// fields come from `previous` (a project folder or project file) instead.
pub fn save_project_carrying(dir: &Path, project: &ProjectFile, keyframes: &[(u32, Vec<KeyframeRecord>)], previous: Option<&Path>) -> Result<PathBuf, IoError> {
    let (target, project) = prepare_save(dir, project, previous)?;
    for (id, kfs) in keyframes {
        let record = project.passes.iter().find(|p| p.id == *id).ok_or_else(|| IoError::Parse(format!("pass {id} is not in the project")))?;
        if !fsutil::is_safe_relative(&record.keyframes) {
            return Err(IoError::Parse(format!("pass {id}: the keyframe file {} is not inside the project folder", record.keyframes)));
        }
        let path = dir.join(&record.keyframes);
        fsutil::ensure_parent(&path)?;
        write_keyframes(&path, kfs)?;
    }
    write_project_file(dir, &target, project.as_ref())
}

/// The place and the carried fields of a save into `dir`: the folder created, the project file
/// named ([`project_file_for_save`]) and the fields this version does not know carried over from
/// the file it replaces (or from `previous` when `dir` has none yet).
fn prepare_save<'a>(dir: &Path, project: &'a ProjectFile, previous: Option<&Path>) -> Result<(PathBuf, std::borrow::Cow<'a, ProjectFile>), IoError> {
    fs::create_dir_all(dir)?;
    let target = project_file_for_save(dir, &project.name)?;
    let mut project = std::borrow::Cow::Borrowed(project);
    let replaced = locate(dir).ok().map(|l| l.file).or_else(|| previous.and_then(|p| locate(p).ok()).map(|l| l.file));
    if let Some(old) = replaced.and_then(|f| read_project_file(&f).ok()) {
        carry_unknown_fields(project.to_mut(), &old);
    }
    Ok((target, project))
}

/// Writes the project file (last, as always) and retires an older `project.json`.
fn write_project_file(dir: &Path, target: &Path, project: &ProjectFile) -> Result<PathBuf, IoError> {
    let json = serde_json::to_string_pretty(project).map_err(|e| IoError::Parse(e.to_string()))?;
    fsutil::atomic_write(target, json.as_bytes())?;
    retire_legacy_file(dir, target, project);
    Ok(target.to_path_buf())
}

/// [`save_project_carrying`] for a save whose pass files (the keyframe files included) the caller
/// has already written — streaming them one pass at a time, so no copy of every pass's keyframes is
/// held: only the project file is written here (last, as always), with the unknown fields carried
/// over from the file it replaces.
pub fn save_project_file_carrying(dir: &Path, project: &ProjectFile, previous: Option<&Path>) -> Result<PathBuf, IoError> {
    let (target, project) = prepare_save(dir, project, previous)?;
    write_project_file(dir, &target, project.as_ref())
}

/// Copies the fields this version does not know from `old` into `project` where `project` does
/// not have them: the top-level ones, and each pass's by pass id (a pass deleted since is gone
/// with its fields).
pub fn carry_unknown_fields(project: &mut ProjectFile, old: &ProjectFile) {
    for (k, v) in &old.other {
        project.other.entry(k.clone()).or_insert_with(|| v.clone());
    }
    for pass in &mut project.passes {
        if let Some(o) = old.passes.iter().find(|o| o.id == pass.id) {
            for (k, v) in &o.other {
                pass.other.entry(k.clone()).or_insert_with(|| v.clone());
            }
        }
    }
}

/// The stamp ([`fsutil::FileStamp`]) of the project file of the project at `path` (a folder or
/// its project file), `None` when there is none.
pub fn project_file_stamp(path: &Path) -> Option<fsutil::FileStamp> {
    locate(path).ok().and_then(|l| fsutil::stamp(&l.file))
}

/// `Err(IoError::Conflict)` when the project file of the project at `dir` is no longer the one
/// with stamp `seen` (taken when the project was opened or last saved here): someone else saved
/// it meanwhile, and saving now would replace their version. `seen: None` (not known) and a
/// project file that is gone (saving puts it back) are not conflicts.
pub fn check_unchanged(dir: &Path, seen: Option<fsutil::FileStamp>) -> Result<(), IoError> {
    let Some(seen) = seen else { return Ok(()) };
    let Ok(location) = locate(dir) else { return Ok(()) };
    match fsutil::stamp(&location.file) {
        Some(now) if now != seen => Err(IoError::Conflict(format!("{} was changed by someone else since it was opened here; saving would replace that version", location.file.display()))),
        _ => Ok(()),
    }
}

/// Replaces a real `project.json` in `dir` by the stub pointing at `target`. A failure only means
/// an older ScanCraft could still open the state before this save, so it is logged, not returned.
fn retire_legacy_file(dir: &Path, target: &Path, project: &ProjectFile) {
    let legacy = dir.join(LEGACY_PROJECT_FILE);
    let Ok(bytes) = fs::read(&legacy) else { return };
    if serde_json::from_slice::<serde_json::Value>(&bytes).ok().is_some_and(|v| moved_to(&v).is_some()) {
        return;
    }
    let name = target.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    let stub = serde_json::json!({
        "format": MOVED_STUB_FORMAT,
        "name": project.name,
        "reference_pass": null,
        "next_pass_id": 0,
        "passes": [],
        MOVED_TO_KEY: name,
        "note": "This project is now saved in the .scancraft file named in moved_to. Open that file with ScanCraft 0.2 or newer.",
    });
    let text = serde_json::to_string_pretty(&stub).unwrap_or_default();
    if let Err(e) = fsutil::atomic_write_optional(&legacy, text.as_bytes()) {
        log::warn!("could not replace {} by a pointer to {name}: {e}", legacy.display());
    }
}

/// Reads the project of `path` ([`locate`]: a `.scancraft` file, its folder, or an older folder
/// with `project.json`) and every pass's keyframes. One pass that cannot be read is an error
/// ([`load_readable`] leaves it out instead).
pub fn load_project(path: &Path) -> Result<(ProjectFile, PassKeyframes), IoError> {
    let (project, passes) = load_readable(path)?;
    let mut keyframes = Vec::with_capacity(passes.len());
    for (id, kfs) in passes {
        keyframes.push((id, kfs?));
    }
    Ok((project, keyframes))
}

/// Each pass's keyframes, or why they could not be read, by pass id.
pub type ReadablePasses = Vec<(u32, Result<Vec<KeyframeRecord>, IoError>)>;

/// [`load_project`], but a pass whose keyframes are missing or damaged only has an error in its
/// place. A project that names a file outside its folder is refused all the same.
pub fn load_readable(path: &Path) -> Result<(ProjectFile, ReadablePasses), IoError> {
    let location = locate(path)?;
    let project = read_project_file(&location.file)?;
    let mut keyframes = Vec::with_capacity(project.passes.len());
    for p in &project.passes {
        let file = resolve(&location.root, &p.keyframes)?;
        let kfs = read_keyframes(&file).map_err(|e| match e {
            IoError::Io(io) if io.kind() == std::io::ErrorKind::NotFound => IoError::Parse(format!("{}: the keyframes of {} ({}) are missing", location.root.display(), p.name, p.keyframes)),
            other => other,
        });
        keyframes.push((p.id, kfs));
    }
    Ok((project, keyframes))
}

/// Parses project JSON (a `.scancraft` file's content).
pub fn parse_project(bytes: &[u8], what: &str) -> Result<ProjectFile, IoError> {
    let project: ProjectFile = serde_json::from_slice(bytes).map_err(|e| IoError::Parse(format!("{what}: {e}")))?;
    if project.format > FORMAT_VERSION {
        return Err(IoError::Unsupported(format!("{what}: the project was saved by a newer version (format {})", project.format)));
    }
    Ok(project)
}

/// Reads and parses a project file.
pub fn read_project_file(file: &Path) -> Result<ProjectFile, IoError> {
    let name = file.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    parse_project(&fs::read(file)?, &name)
}

/// Whether `path` is a project ([`locate`] finds one).
pub fn is_project(path: &Path) -> bool {
    locate(path).is_ok()
}

/// Resolves a file the project names (keyframes, surfaces, outputs, colour keyframes) inside its
/// folder `dir`. Refused when the stored path is not a plain relative path inside the folder
/// ([`fsutil::is_safe_relative`]: absolute, a drive or share such as `\\host\share`, `..`, or
/// backslashes): ScanCraft writes only such paths, and a project or bundle from someone else must
/// never make it read files elsewhere on this computer or on the network. (Raw recordings, which
/// may be stored elsewhere, are never read on open.)
pub fn resolve(dir: &Path, stored: &str) -> Result<PathBuf, IoError> {
    if !fsutil::is_safe_relative(stored) {
        return Err(IoError::Parse(format!("{}: the project names the file {stored:?}, which is not inside its folder", dir.display())));
    }
    Ok(dir.join(stored))
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Quat, Vec3};

    fn keyframe(id: u64, n: usize) -> KeyframeRecord {
        KeyframeRecord {
            id,
            rotation: Quat::from_rotation_z(0.1 * id as f32).to_array(),
            translation: [id as f32, -2.5, 300.0],
            rmse_mm: 0.21,
            visibility_conflict: 0.03,
            new_points: 1234,
            discarded: id.is_multiple_of(3),
            keyframe: true,
            imu: id.is_multiple_of(2).then_some([0.0, 0.0, 0.38268343, 0.9238795]),
            centroid: [1.0, 250.0, -3.0],
            points: (0..n).map(|i| ([i as f32 * 0.5, 250.0, -(i as f32)], [0, -127, (i % 7) as i8])).collect(),
        }
    }

    #[test]
    fn project_round_trips() {
        let dir = std::env::temp_dir().join(format!("scancraft-project-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        let pass = |id: u32, status: &str| PassRecord {
            id,
            name: format!("Pass {id}"),
            scan_config: serde_json::json!({ "light": "FullFieldHd", "accuracy": "Standard" }),
            device: serde_json::json!({ "model": "POP 4" }),
            frames: 321,
            transform: Transform { translation: Vec3::new(10.0, -3.0, 2.0), rotation: Quat::from_rotation_x(3.0), scale: Vec3::ONE },
            alignment: AlignmentRecord { status: status.into(), method: Some("auto".into()), overlap: Some(0.4), rmse_mm: Some(0.2), visibility_conflict: Some(0.01), ..Default::default() },
            weight: 2.0,
            included: id != 3,
            visible: true,
            start: "moved".into(),
            keyframes: keyframes_path(id),
            raw_recording: None,
            table_cut: None,
            other: Default::default(),
        };
        let project = ProjectFile {
            format: FORMAT_VERSION,
            name: "Bracket".into(),
            reference_pass: Some(1),
            next_pass_id: 4,
            passes: vec![pass(1, "reference"), pass(2, "aligned"), pass(3, "unaligned")],
            outputs: vec![OutputRecord { kind: "merged".into(), file: "outputs/merged.ply".into(), points: 42, passes: vec![1, 2] }],
            settings: serde_json::json!({ "min_mm": 150.0 }),
            notes: String::new(),
            merged_table_cut: None,
            other: Default::default(),
        };
        let kfs = vec![(1, vec![keyframe(0, 10), keyframe(1, 0)]), (2, vec![keyframe(5, 100)]), (3, Vec::new())];
        save_project(&dir, &project, &kfs).unwrap();
        assert!(is_project(&dir));
        let (loaded, loaded_kfs) = load_project(&dir).unwrap();
        assert_eq!(loaded, project);
        assert_eq!(loaded_kfs, kfs);
        // Saving again over it works (the JSON is replaced, not appended).
        save_project(&dir, &loaded, &loaded_kfs).unwrap();
        assert_eq!(load_project(&dir).unwrap().0, project);
        let _ = fs::remove_dir_all(&dir);
    }

    fn small_project(name: &str) -> ProjectFile {
        ProjectFile {
            format: FORMAT_VERSION,
            name: name.into(),
            reference_pass: Some(1),
            next_pass_id: 2,
            passes: vec![PassRecord {
                id: 1,
                name: "Pass 1".into(),
                scan_config: serde_json::json!({}),
                device: serde_json::json!({}),
                frames: 1,
                transform: Transform::default(),
                alignment: AlignmentRecord { status: "reference".into(), ..Default::default() },
                weight: 1.0,
                included: true,
                visible: true,
                start: "moved".into(),
                keyframes: keyframes_path(1),
                raw_recording: None,
                table_cut: None,
                other: Default::default(),
            }],
            outputs: Vec::new(),
            settings: serde_json::json!({}),
            notes: String::new(),
            merged_table_cut: None,
            other: Default::default(),
        }
    }

    fn temp(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("scancraft-projectfile-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        dir
    }

    #[test]
    fn the_project_file_is_named_after_the_project_and_found_by_folder_or_file() {
        let dir = temp("named");
        let kfs = vec![(1, vec![keyframe(1, 5)])];
        let file = save_project(&dir, &small_project("Bracket: left / v2"), &kfs).unwrap();
        assert_eq!(file, dir.join("Bracket_ left _ v2.scancraft"));
        assert!(!dir.join(LEGACY_PROJECT_FILE).exists(), "no project.json is written");
        let location = locate(&dir).unwrap();
        assert_eq!((location.file.as_path(), location.legacy), (file.as_path(), false));
        assert_eq!(locate(&file).unwrap().root, dir);
        assert_eq!(load_project(&file).unwrap(), load_project(&dir).unwrap());
        assert!(is_project(&dir) && is_project(&file));
        // A renamed project keeps its file.
        assert_eq!(save_project(&dir, &small_project("Other name"), &kfs).unwrap(), file);
        assert_eq!(load_project(&dir).unwrap().0.name, "Other name");
        // Two project files in one folder are refused, by folder and on save.
        fs::copy(&file, dir.join("Second.scancraft")).unwrap();
        let err = load_project(&dir).unwrap_err().to_string();
        assert!(err.contains("several project files") && err.contains("Second.scancraft"), "{err}");
        assert!(save_project(&dir, &small_project("x"), &kfs).is_err());
        assert!(load_project(&file).is_ok(), "naming the file is not ambiguous");
        // Neither a bundle nor an empty folder is a project.
        let empty = temp("empty");
        fs::create_dir_all(&empty).unwrap();
        assert!(matches!(load_project(&empty), Err(IoError::NotAProject(_))));
        fs::write(empty.join("P.scancraftz"), b"zip").unwrap();
        assert!(matches!(locate(&empty.join("P.scancraftz")), Err(IoError::Unsupported(_))));
        assert_eq!(file_stem_for("  ...  "), None);
        assert_eq!(file_stem_for("con").as_deref(), Some("con_"));
        assert_eq!(file_stem_for("Part.v2.").as_deref(), Some("Part.v2"));
        let _ = fs::remove_dir_all(&dir);
        let _ = fs::remove_dir_all(&empty);
    }

    #[test]
    fn an_older_project_json_folder_opens_and_is_moved_on_save() {
        let dir = temp("legacy");
        let kfs = vec![(1, vec![keyframe(1, 5)])];
        fs::create_dir_all(dir.join("pass-1")).unwrap();
        write_keyframes(&dir.join(keyframes_path(1)), &kfs[0].1).unwrap();
        fs::write(dir.join(LEGACY_PROJECT_FILE), serde_json::to_string_pretty(&small_project("Old")).unwrap()).unwrap();
        let location = locate(&dir).unwrap();
        assert!(location.legacy);
        assert_eq!(locate(&dir.join(LEGACY_PROJECT_FILE)).unwrap(), location);
        let (project, loaded) = load_project(&dir).unwrap();
        assert_eq!((project.name.as_str(), &loaded), ("Old", &kfs));

        let file = save_project(&dir, &project, &loaded).unwrap();
        assert_eq!(file, dir.join("Old.scancraft"));
        assert!(!locate(&dir).unwrap().legacy);
        // project.json is now a stub that versions before the .scancraft file refuse (they read
        // it as a ProjectFile and stop at the format), and that names the new file.
        let stub = fs::read_to_string(dir.join(LEGACY_PROJECT_FILE)).unwrap();
        let as_old_app: ProjectFile = serde_json::from_str(&stub).unwrap();
        assert!(as_old_app.format > FORMAT_VERSION && as_old_app.passes.is_empty());
        assert!(stub.contains("Old.scancraft"));
        assert_eq!(load_project(&dir).unwrap().0, project);
        // A later save leaves the stub as it is.
        save_project(&dir, &project, &loaded).unwrap();
        assert_eq!(fs::read_to_string(dir.join(LEGACY_PROJECT_FILE)).unwrap(), stub);
        // The stub without its file says what is missing.
        fs::remove_file(&file).unwrap();
        let err = load_project(&dir).unwrap_err().to_string();
        assert!(err.contains("Old.scancraft") && err.contains("missing"), "{err}");
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_failed_save_leaves_the_previous_project_intact() {
        let dir = temp("atomic");
        let kfs = vec![(1, vec![keyframe(1, 5)])];
        let file = save_project(&dir, &small_project("Safe"), &kfs).unwrap();
        let before = fs::read(&file).unwrap();
        // The temporary file cannot be created: a folder is in its way.
        fs::create_dir_all(fsutil::tmp_path(&file)).unwrap();
        assert!(save_project(&dir, &small_project("Safe, renamed"), &kfs).is_err());
        assert_eq!(fs::read(&file).unwrap(), before);
        assert_eq!(load_project(&dir).unwrap().0.name, "Safe");
        // Same for a keyframe file: the old one stays and the project still opens.
        fs::remove_dir_all(fsutil::tmp_path(&file)).unwrap();
        let kf = dir.join(keyframes_path(1));
        fs::create_dir_all(fsutil::tmp_path(&kf)).unwrap();
        assert!(save_project(&dir, &small_project("Safe"), &[(1, vec![keyframe(2, 9)])]).is_err());
        assert_eq!(load_project(&dir).unwrap().1, kfs);
        // A missing keyframe file is named.
        fs::remove_dir_all(fsutil::tmp_path(&kf)).unwrap();
        fs::remove_file(&kf).unwrap();
        let err = load_project(&dir).unwrap_err().to_string();
        assert!(err.contains("keyframes of Pass 1") && err.contains("missing"), "{err}");
        // A keyframe path leaving the folder is refused on save.
        let mut escaping = small_project("Safe");
        escaping.passes[0].keyframes = "../outside.bin".into();
        assert!(save_project(&dir, &escaping, &kfs).is_err());
        assert_eq!(empty_keyframes().len(), 16);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn marker_maps_round_trip() {
        let path = std::env::temp_dir().join(format!("scancraft-markers-{}", std::process::id())).join(markers_path(7));
        let markers = vec![
            MarkerRecord { centre: [1.0, -2.5, 300.25], normal: None, radius_mm: None },
            MarkerRecord { centre: [4.0, 5.0, 6.0], normal: Some([0.0, 0.6, -0.8]), radius_mm: Some(3.05) },
        ];
        write_markers(&path, &markers).unwrap();
        assert_eq!(read_markers(&path).unwrap(), markers);
        // A tracker marker stores its centre only.
        let text = fs::read_to_string(&path).unwrap();
        assert_eq!(text.matches("radius_mm").count(), 1, "{text}");
        // A newer format and a damaged file are errors, not a panic or an empty map.
        fs::write(&path, r#"{"format": 9, "markers": []}"#).unwrap();
        assert!(matches!(read_markers(&path), Err(IoError::Unsupported(_))));
        fs::write(&path, "{").unwrap();
        assert!(read_markers(&path).is_err());
        let _ = fs::remove_dir_all(path.parent().unwrap().parent().unwrap());
    }

    #[test]
    fn a_non_finite_marker_does_not_lose_the_others() {
        let path = std::env::temp_dir().join(format!("scancraft-markers-nan-{}", std::process::id())).join(markers_path(3));
        let good = MarkerRecord { centre: [1.0, 2.0, 3.0], normal: Some([0.0, 0.0, 1.0]), radius_mm: Some(3.0) };
        let markers = vec![
            good,
            MarkerRecord { centre: [f32::NAN, 1.0, 2.0], normal: None, radius_mm: None },
            MarkerRecord { centre: [f32::INFINITY, 1.0, 2.0], normal: None, radius_mm: None },
            MarkerRecord { centre: [4.0, 5.0, 6.0], normal: Some([f32::NAN, 0.0, 1.0]), radius_mm: Some(f32::INFINITY) },
        ];
        write_markers(&path, &markers).unwrap();
        let text = fs::read_to_string(&path).unwrap();
        assert!(!text.contains("null"), "{text}");
        let expected = vec![good, MarkerRecord { centre: [4.0, 5.0, 6.0], normal: None, radius_mm: None }];
        assert_eq!(read_markers(&path).unwrap(), expected);
        // A file written before this fix (serde_json's `null` for NaN) keeps its readable entries.
        fs::write(&path, r#"{"format": 1, "markers": [{"centre": [null, 1.0, 2.0]}, {"centre": [1.0, 2.0, 3.0]}, {"centre": [1e300, 0, 0]}]}"#).unwrap();
        assert_eq!(read_markers(&path).unwrap(), vec![MarkerRecord { centre: [1.0, 2.0, 3.0], normal: None, radius_mm: None }]);
        let _ = fs::remove_dir_all(path.parent().unwrap().parent().unwrap());
    }

    #[test]
    fn keyframe_records_round_trip_the_keyframe_flag() {
        // A pose-led pass stores fused frames that are not keyframes; the flag must survive the
        // file, and a file written before the flag existed must read every frame as a keyframe.
        let path = std::env::temp_dir().join(format!("scancraft-kf-flags-{}.bin", std::process::id()));
        let mut fused_only = keyframe(1, 3);
        fused_only.keyframe = false;
        let kf = keyframe(2, 2);
        write_keyframes(&path, &[fused_only.clone(), kf.clone()]).unwrap();
        assert_eq!(read_keyframes(&path).unwrap(), vec![fused_only.clone(), kf.clone()]);

        // Clear bit 2 of the first record's flags byte: what an older writer produced.
        let mut bytes = fs::read(&path).unwrap();
        let flags = 4 + 4 + 8 + 8 + 7 * 4 + 4 + 4 + 8; // magic, version, count, then the record
        assert_eq!(bytes[flags], 4, "the fused-only frame's flags");
        bytes[flags] = 0;
        fs::write(&path, &bytes).unwrap();
        fused_only.keyframe = true;
        assert_eq!(read_keyframes(&path).unwrap(), vec![fused_only, kf], "an old file has only keyframes");
        let _ = fs::remove_file(&path);
    }

    #[test]
    fn rejects_foreign_files() {
        let path = std::env::temp_dir().join(format!("scancraft-not-keyframes-{}.bin", std::process::id()));
        fs::write(&path, b"PLY\n....").unwrap();
        assert!(read_keyframes(&path).is_err());
        assert!(read_keyframe_views(&path).is_err());
        let _ = fs::remove_file(path);
    }

    #[test]
    fn keyframe_views_round_trip() {
        let path = std::env::temp_dir().join(format!("scancraft-views-{}.bin", std::process::id()));
        let records = vec![
            KeyframeViewRecord {
                keyframe_id: 4,
                view: Some(FreeSpaceViewRecord {
                    width: 4,
                    height: 3,
                    fx: 20.0,
                    fy: 20.0,
                    cx: 1.5,
                    cy: 1.0,
                    scale_mm: 0.1,
                    near_u16: (0..12).map(|i| if i == 5 { 3000 } else { 0 }).collect(),
                }),
                registration: vec![([1.0, 2.0, 3.0], [0, 0, 127])],
                coarse_voxels: Some(5),
            },
            KeyframeViewRecord { keyframe_id: 7, view: None, registration: Vec::new(), coarse_voxels: None },
        ];
        write_keyframe_views(&path, &records).unwrap();
        assert_eq!(read_keyframe_views(&path).unwrap(), records);
        let _ = fs::remove_file(path);
    }

    #[test]
    fn places_round_trip_and_a_damaged_file_is_refused() {
        let path = std::env::temp_dir().join(format!("scancraft-places-{}.bin", std::process::id()));
        let place = |id: u64, n: usize| PlaceFrameRecord {
            stored: id + 100,
            frame: keyframe(id, 0),
            view: KeyframeViewRecord { keyframe_id: id, view: None, registration: vec![([1.0, 2.0, 3.0], [0, 0, 127]); n], coarse_voxels: Some(4) },
            picture: (0..n).map(|i| ([i as u16, 9], [i as f32, 0.5, 300.0], [i as u64, 1, 2, u64::MAX])).collect(),
        };
        let places = vec![place(3, 5), place(7, 0)];
        let refs: Vec<PlaceFrameRef> = places.iter().map(|p| PlaceFrameRef { stored: p.stored, frame: (&p.frame).into(), view: (&p.view).into(), picture: p.picture.clone() }).collect();
        write_places(&path, 42, &refs).unwrap();
        assert_eq!(read_places(&path).unwrap(), (42, places));
        let whole = fs::read(&path).unwrap();
        for cut in [3, 20, 30, 150, whole.len() - 1] {
            fs::write(&path, &whole[..cut]).unwrap();
            assert!(read_places(&path).is_err(), "cut at {cut}");
        }
        let mut absurd = whole;
        absurd[16..24].copy_from_slice(&u64::MAX.to_le_bytes());
        fs::write(&path, &absurd).unwrap();
        assert!(matches!(read_places(&path), Err(IoError::Truncated(_))));
        let _ = fs::remove_file(path);
    }

    /// A damaged `views.bin`: counts larger than the file, or an absurd coarse-cell width.
    #[test]
    fn a_damaged_views_file_is_refused_before_allocating_and_clamps_coarse_voxels() {
        use byteorder::WriteBytesExt;
        let path = std::env::temp_dir().join(format!("scancraft-views-bad-{}.bin", std::process::id()));
        let header = |count: u64| {
            let mut b = Vec::new();
            b.extend_from_slice(VIEWS_MAGIC);
            b.write_u32::<LittleEndian>(VIEWS_VERSION).unwrap();
            b.write_u64::<LittleEndian>(count).unwrap();
            b
        };
        // More records than bytes.
        fs::write(&path, header(900_000)).unwrap();
        assert!(matches!(read_keyframe_views(&path), Err(IoError::Truncated(_))), "{:?}", read_keyframe_views(&path));
        // A view of 16 M cells in a file of a few bytes.
        let mut b = header(1);
        b.write_u64::<LittleEndian>(1).unwrap();
        b.write_u8(1).unwrap();
        b.write_u32::<LittleEndian>(4000).unwrap();
        b.write_u32::<LittleEndian>(4000).unwrap();
        for f in [1.0f32; 5] {
            b.write_f32::<LittleEndian>(f).unwrap();
        }
        fs::write(&path, &b).unwrap();
        assert!(matches!(read_keyframe_views(&path), Err(IoError::Truncated(_))), "{:?}", read_keyframe_views(&path));
        // A registration sample larger than the file.
        let mut b = header(1);
        b.write_u64::<LittleEndian>(1).unwrap();
        b.write_u8(0).unwrap();
        b.write_u64::<LittleEndian>(10_000_000).unwrap();
        fs::write(&path, &b).unwrap();
        assert!(matches!(read_keyframe_views(&path), Err(IoError::Truncated(_))), "{:?}", read_keyframe_views(&path));
        // A coarse width of a billion cells is limited; a plain one is kept; zero is none.
        let records: Vec<KeyframeViewRecord> = [1_000_000_000, 5, 0, -3].iter().enumerate().map(|(i, &c)| KeyframeViewRecord { keyframe_id: i as u64, view: None, registration: Vec::new(), coarse_voxels: Some(c) }).collect();
        write_keyframe_views(&path, &records).unwrap();
        let read: Vec<Option<i32>> = read_keyframe_views(&path).unwrap().iter().map(|r| r.coarse_voxels).collect();
        assert_eq!(read, vec![Some(MAX_COARSE_VOXELS), Some(5), None, None]);
        let _ = fs::remove_file(path);
    }

    #[test]
    fn fields_of_a_later_version_are_kept_on_save() {
        let dir = temp("forward");
        let kfs = vec![(1, vec![keyframe(0, 3)])];
        let file = save_project(&dir, &small_project("Bracket"), &kfs).unwrap();
        // A later version adds fields at the top level and in a pass (and a pass it knows).
        let mut json: serde_json::Value = serde_json::from_slice(&fs::read(&file).unwrap()).unwrap();
        json["thumbnail"] = serde_json::json!({ "file": "thumb.png", "size": [256, 256] });
        json["passes"][0]["lighting"] = serde_json::json!("dome");
        fs::write(&file, serde_json::to_vec_pretty(&json).unwrap()).unwrap();

        // Read here: the unknown fields are held, and written back as they were.
        let (loaded, loaded_kfs) = load_project(&dir).unwrap();
        assert_eq!(loaded.other.get("thumbnail"), Some(&json["thumbnail"]));
        assert_eq!(loaded.passes[0].other.get("lighting"), Some(&serde_json::json!("dome")));
        save_project(&dir, &loaded, &loaded_kfs).unwrap();
        let again: serde_json::Value = serde_json::from_slice(&fs::read(&file).unwrap()).unwrap();
        assert_eq!(again["thumbnail"], json["thumbnail"]);
        assert_eq!(again["passes"][0]["lighting"], "dome");

        // A caller that builds the project from scratch (the app does) keeps them too: they come
        // from the file being replaced. A field the caller sets wins; a deleted pass's are gone.
        let mut fresh = small_project("Bracket");
        fresh.other.insert("thumbnail".into(), serde_json::json!("mine"));
        fresh.passes.push(PassRecord { id: 2, keyframes: keyframes_path(2), ..fresh.passes[0].clone() });
        save_project(&dir, &fresh, &[(1, vec![keyframe(0, 3)]), (2, Vec::new())]).unwrap();
        let (loaded, _) = load_project(&dir).unwrap();
        assert_eq!(loaded.other.get("thumbnail"), Some(&serde_json::json!("mine")));
        assert_eq!(loaded.passes[0].other.get("lighting"), Some(&serde_json::json!("dome")));
        assert!(loaded.passes[1].other.is_empty(), "pass 2 is new: nothing to carry");

        // Save As into a new folder takes them from the previous project.
        let moved = temp("forward-moved");
        save_project_carrying(&moved, &small_project("Bracket"), &kfs, Some(&dir)).unwrap();
        let (copied, _) = load_project(&moved).unwrap();
        assert_eq!(copied.other.get("thumbnail"), Some(&serde_json::json!("mine")));
        assert_eq!(copied.passes[0].other.get("lighting"), Some(&serde_json::json!("dome")));
        // A newer *format* is still refused, unknown fields or not.
        json["format"] = serde_json::json!(FORMAT_VERSION + 1);
        fs::write(&file, serde_json::to_vec(&json).unwrap()).unwrap();
        assert!(matches!(load_project(&dir), Err(IoError::Unsupported(_))));
        let _ = fs::remove_dir_all(&dir);
        let _ = fs::remove_dir_all(&moved);
    }

    #[test]
    fn a_project_file_changed_by_someone_else_is_a_conflict() {
        let dir = temp("conflict");
        let kfs = vec![(1, vec![keyframe(0, 3)])];
        save_project(&dir, &small_project("Bracket"), &kfs).unwrap();
        let seen = project_file_stamp(&dir);
        assert!(seen.is_some());
        assert!(check_unchanged(&dir, seen).is_ok());
        assert!(check_unchanged(&dir, None).is_ok(), "not known: no conflict");
        // Someone else saves (another size, a later time).
        std::thread::sleep(std::time::Duration::from_millis(20));
        save_project(&dir, &small_project("Bracket, edited elsewhere"), &kfs).unwrap();
        match check_unchanged(&dir, seen) {
            Err(IoError::Conflict(why)) => assert!(why.contains("changed by someone else"), "{why}"),
            other => panic!("{other:?}"),
        }
        // Gone: saving puts it back, no conflict.
        let file = locate(&dir).unwrap().file;
        fs::remove_file(&file).unwrap();
        assert!(check_unchanged(&dir, seen).is_ok());
        let _ = fs::remove_dir_all(&dir);
    }
    #[test]
    fn files_named_outside_the_project_folder_are_never_read() {
        let dir = temp("outside");
        // A keyframe file elsewhere on this computer that a crafted project names.
        let private = dir.join("private");
        fs::create_dir_all(&private).unwrap();
        let secret = private.join("secret.bin");
        write_keyframes(&secret, &[keyframe(7, 2)]).unwrap();
        let project_dir = dir.join("Evil");
        save_project(&project_dir, &small_project("Evil"), &[(1, vec![keyframe(1, 1)])]).unwrap();
        let file = locate(&project_dir).unwrap().file;
        for stored in [secret.display().to_string(), "../private/secret.bin".into(), r"\\attacker.example\s\k.bin".into(), r"pass-1\keyframes.bin".into(), "C:secret.bin".into()] {
            let mut p = read_project_file(&file).unwrap();
            p.passes[0].keyframes = stored.clone();
            fs::write(&file, serde_json::to_vec_pretty(&p).unwrap()).unwrap();
            match load_project(&project_dir) {
                Err(IoError::Parse(why)) => assert!(why.contains("not inside its folder"), "{stored}: {why}"),
                other => panic!("{stored}: {other:?}"),
            }
        }
        assert!(resolve(&project_dir, "pass-1/keyframes.bin").is_ok());
        let _ = fs::remove_dir_all(&dir);
    }

    /// The streamed writers ([`KeyframesWriter`], [`KeyframeViewsWriter`]) write byte for byte what
    /// the slice writers write for the same records — a save can stream one record at a time
    /// without changing a single byte of the files.
    #[test]
    fn streaming_writers_write_the_same_bytes_as_the_slice_writers() {
        let dir = temp("streaming");
        fs::create_dir_all(&dir).unwrap();
        let mut fused = keyframe(9, 7);
        fused.keyframe = false;
        fused.discarded = true;
        fused.imu = None;
        let records = vec![keyframe(0, 10), keyframe(1, 0), fused, keyframe(4, 3)];
        for (name, records) in [("full", records.clone()), ("empty", Vec::new())] {
            let (slice_path, stream_path) = (dir.join(format!("{name}-slice.bin")), dir.join(format!("{name}-stream.bin")));
            write_keyframes(&slice_path, &records).unwrap();
            let mut w = KeyframesWriter::create(&stream_path, records.len() as u64).unwrap();
            for k in &records {
                w.write_record(&k.into()).unwrap();
            }
            w.finish().unwrap();
            assert_eq!(fs::read(&slice_path).unwrap(), fs::read(&stream_path).unwrap(), "keyframes {name}");
            assert_eq!(read_keyframes(&stream_path).unwrap(), records, "keyframes {name} read back");
        }
        let views = vec![
            KeyframeViewRecord {
                keyframe_id: 4,
                view: Some(FreeSpaceViewRecord { width: 4, height: 3, fx: 20.0, fy: 21.0, cx: 1.5, cy: 1.0, scale_mm: 0.1, near_u16: (0..12).map(|i| i * 7).collect() }),
                registration: vec![([1.0, 2.0, 3.0], [0, 0, 127]), ([-1.0, 0.5, 2.0], [3, -3, 100])],
                coarse_voxels: Some(5),
            },
            KeyframeViewRecord { keyframe_id: 7, view: None, registration: Vec::new(), coarse_voxels: None },
            KeyframeViewRecord { keyframe_id: 8, view: None, registration: vec![([0.0; 3], [1, 2, 3])], coarse_voxels: Some(3) },
        ];
        for (name, records) in [("full", views.clone()), ("empty", Vec::new())] {
            let (slice_path, stream_path) = (dir.join(format!("{name}-views-slice.bin")), dir.join(format!("{name}-views-stream.bin")));
            write_keyframe_views(&slice_path, &records).unwrap();
            let mut w = KeyframeViewsWriter::create(&stream_path, records.len() as u64).unwrap();
            for v in &records {
                w.write_record(&v.into()).unwrap();
            }
            w.finish().unwrap();
            assert_eq!(fs::read(&slice_path).unwrap(), fs::read(&stream_path).unwrap(), "views {name}");
            assert_eq!(read_keyframe_views(&stream_path).unwrap(), records, "views {name} read back");
        }
        // A view whose length does not match its dimensions is refused by both.
        let bad = KeyframeViewRecord {
            keyframe_id: 1,
            view: Some(FreeSpaceViewRecord { width: 4, height: 4, fx: 0.0, fy: 0.0, cx: 0.0, cy: 0.0, scale_mm: 1.0, near_u16: vec![0; 3] }),
            registration: Vec::new(),
            coarse_voxels: None,
        };
        assert!(write_keyframe_views(&dir.join("bad-slice.bin"), &[bad.clone()]).is_err());
        let mut w = KeyframeViewsWriter::create(&dir.join("bad-stream.bin"), 1).unwrap();
        assert!(w.write_record(&(&bad).into()).is_err());
        let _ = fs::remove_dir_all(&dir);
    }

    /// A save that writes its pass files itself streams only the project file here: the same bytes
    /// [`save_project_carrying`] writes, and no keyframe file it was not given.
    #[test]
    fn the_project_file_only_save_writes_the_same_project_file() {
        let dir = temp("fileonly");
        let (a, b) = (dir.join("a"), dir.join("b"));
        let project = small_project("Bracket");
        let kfs = vec![(1, vec![keyframe(0, 3), keyframe(1, 2)])];
        let file_a = save_project_carrying(&a, &project, &kfs, None).unwrap();
        // The caller wrote the pass files (streamed, as the app does), then the project file.
        fs::create_dir_all(b.join("pass-1")).unwrap();
        write_keyframes(&b.join(keyframes_path(1)), &kfs[0].1).unwrap();
        let file_b = save_project_file_carrying(&b, &project, None).unwrap();
        assert_eq!(file_a.file_name(), file_b.file_name());
        assert_eq!(fs::read(&file_a).unwrap(), fs::read(&file_b).unwrap(), "the project file is byte for byte the same");
        assert_eq!(fs::read(a.join(keyframes_path(1))).unwrap(), fs::read(b.join(keyframes_path(1))).unwrap());
        // Unknown fields of the file being replaced are carried over, as with save_project_carrying.
        let mut json: serde_json::Value = serde_json::from_slice(&fs::read(&file_b).unwrap()).unwrap();
        json["thumbnail"] = serde_json::json!({ "file": "thumb.png" });
        json["passes"][0]["lighting"] = serde_json::json!("dome");
        fs::write(&file_b, serde_json::to_vec_pretty(&json).unwrap()).unwrap();
        save_project_file_carrying(&b, &project, None).unwrap();
        let carried: serde_json::Value = serde_json::from_slice(&fs::read(&file_b).unwrap()).unwrap();
        assert_eq!(carried["thumbnail"], serde_json::json!({ "file": "thumb.png" }));
        assert_eq!(carried["passes"][0]["lighting"], serde_json::json!("dome"));
        let _ = fs::remove_dir_all(&dir);
    }
}
