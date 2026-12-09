//! Marker-verified line pairings kept between scans, next to the per-scanner plane cache.
//!
//! Cross-line planes are calibrated from pairings whose line passed a marker at the marker's
//! depth. Those pairings do not depend on the planes or the pose, so they stay valid for the
//! scanner: every marker pass adds to them, and the plane set is calibrated again from all of them
//! until it is final ([`crate::MARKER_FINAL_PAIRINGS`] per family). Before 2026-12-09 only one
//! pass's pairings were used, and a set from 181 + 272 pairings (9 + 8 planes, against 23 + 25 from
//! the scraper scan's 4 300) was stored for good; lines whose plane was missing were paired wrongly
//! (strays).
//!
//! Stored per line: its family and up to [`STORED_POINTS_PER_LINE`] of its points (the plane fit
//! needs a few points along the line, not every sample); `left` is renumbered per frame.

use crate::planes::FrameCandidates;
use crate::stereo::Candidate;
use glam::Vec3;
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

/// Points kept per line in the file (evenly spread, both ends included).
pub const STORED_POINTS_PER_LINE: usize = 24;

#[derive(Serialize, Deserialize)]
struct Stored {
    version: u32,
    /// The plane set stored beside was calibrated from these pairings when they were all there:
    /// it is final. Unset while it is refined (a pass may end before the set from the newest
    /// pairings is in use).
    #[serde(default)]
    complete: bool,
    frames: Vec<Vec<StoredLine>>,
}

#[derive(Serialize, Deserialize)]
struct StoredLine {
    family: i8,
    points: Vec<[f32; 3]>,
}

/// The pairings file beside a plane cache file: `laser_planes_<pattern>_<key>.json` ->
/// `laser_pairings_<pattern>_<key>.json`.
pub fn pairings_file(planes_file: &Path) -> PathBuf {
    let name = planes_file.file_name().map(|n| n.to_string_lossy().replacen("laser_planes_", "laser_pairings_", 1)).unwrap_or_else(|| "laser_pairings.json".into());
    planes_file.with_file_name(name)
}

/// Pairings per family (index 0: family -1, 1: family +1).
pub fn count(frames: &[FrameCandidates]) -> [usize; 2] {
    let mut n = [0usize; 2];
    for f in frames {
        for &fam in &f.families {
            n[usize::from(fam > 0)] += 1;
        }
    }
    n
}

fn thin(points: &[Vec3]) -> Vec<[f32; 3]> {
    if points.len() <= STORED_POINTS_PER_LINE {
        return points.iter().map(|p| p.to_array()).collect();
    }
    let last = points.len() - 1;
    (0..STORED_POINTS_PER_LINE).map(|k| points[k * last / (STORED_POINTS_PER_LINE - 1)].to_array()).collect()
}

/// Reads stored pairings and whether the set beside them is final; `None` when the file is
/// missing or unreadable.
pub fn load(path: &Path) -> Option<(Vec<FrameCandidates>, bool)> {
    let stored: Stored = serde_json::from_str(&std::fs::read_to_string(path).ok()?).ok()?;
    if stored.version != 1 {
        return None;
    }
    let complete = stored.complete;
    Some((
        stored
            .frames
            .into_iter()
            .map(|lines| FrameCandidates {
                families: lines.iter().map(|l| l.family).collect(),
                candidates: lines
                    .into_iter()
                    .enumerate()
                    .map(|(i, l)| {
                        let points: Vec<Vec3> = l.points.into_iter().map(Vec3::from_array).collect();
                        Candidate { left: i, right: i, pixels: vec![(0.0, 0.0); points.len()], points }
                    })
                    .collect(),
            })
            .collect(),
        complete,
    ))
}

fn thinned(frames: &[FrameCandidates], complete: bool) -> Stored {
    Stored { version: 1, complete, frames: frames.iter().map(|f| f.candidates.iter().zip(&f.families).map(|(c, &family)| StoredLine { family, points: thin(&c.points) }).collect()).collect() }
}

/// One writer at a time (they share the temporary file), and never an older list over a newer
/// one: the lock holds the sequence number of the last list written per file.
static WRITTEN: std::sync::Mutex<Vec<(PathBuf, u64)>> = std::sync::Mutex::new(Vec::new());
static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
static PENDING: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

fn write(path: &Path, stored: &Stored, seq: u64) -> std::io::Result<()> {
    let mut written = WRITTEN.lock().unwrap_or_else(|e| e.into_inner());
    match written.iter_mut().find(|(p, _)| p == path) {
        Some((_, last)) if seq < *last => return Ok(()),
        Some((_, last)) => *last = seq,
        None => written.push((path.to_path_buf(), seq)),
    }
    let json = serde_json::to_vec(stored).map_err(std::io::Error::other)?;
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir)?;
    }
    let tmp = path.with_extension("json.tmp");
    {
        use std::io::Write;
        let mut f = std::fs::File::create(&tmp)?;
        f.write_all(&json)?;
        f.sync_all()?;
    }
    std::fs::rename(&tmp, path)
}

/// Writes the pairings (thinned) through a temporary file, so a crash or power loss never leaves
/// half a file.
pub fn save(path: &Path, frames: &[FrameCandidates], complete: bool) -> std::io::Result<()> {
    write(path, &thinned(frames, complete), NEXT.fetch_add(1, std::sync::atomic::Ordering::SeqCst))
}

/// [`save`] on a worker thread (the list is thinned and numbered here, on the caller's thread).
pub fn save_in_background(path: PathBuf, frames: &[FrameCandidates], complete: bool) {
    let stored = thinned(frames, complete);
    let seq = NEXT.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
    PENDING.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
    std::thread::spawn(move || {
        if let Err(e) = write(&path, &stored, seq) {
            log::warn!("laser planes: pairings not saved to {}: {e}", path.display());
        }
        PENDING.fetch_sub(1, std::sync::atomic::Ordering::SeqCst);
    });
}

/// Waits until background writes are done (tests, end of a replay).
pub fn wait_for_writes() {
    while PENDING.load(std::sync::atomic::Ordering::SeqCst) > 0 {
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pairings_round_trip_thinned_beside_the_plane_file() {
        let dir = std::env::temp_dir().join(format!("scancraft-pairings-{}", std::process::id()));
        let planes = dir.join("laser_planes_cross_00ff.json");
        let path = pairings_file(&planes);
        assert_eq!(path.file_name().unwrap(), "laser_pairings_cross_00ff.json");
        let line = |n: usize, z: f32| Candidate { left: 7, right: 3, points: (0..n).map(|i| Vec3::new(i as f32, 0.0, z)).collect(), pixels: vec![(1.0, 2.0); n] };
        let frames = vec![FrameCandidates { candidates: vec![line(100, 200.0), line(5, 210.0)], families: vec![1, -1] }, FrameCandidates { candidates: vec![line(30, 220.0)], families: vec![1] }];
        save(&path, &frames, true).unwrap();
        let (back, complete) = load(&path).unwrap();
        assert!(complete);
        assert_eq!(count(&back), [1, 2]);
        assert_eq!(back[0].candidates[0].points.len(), STORED_POINTS_PER_LINE);
        assert_eq!(back[0].candidates[0].points[0], Vec3::new(0.0, 0.0, 200.0));
        assert_eq!(*back[0].candidates[0].points.last().unwrap(), Vec3::new(99.0, 0.0, 200.0), "both ends kept");
        assert_eq!(back[0].candidates[1].points.len(), 5);
        assert_ne!(back[0].candidates[0].left, back[0].candidates[1].left, "lines of a frame stay apart");
        assert!(load(&dir.join("missing.json")).is_none());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
