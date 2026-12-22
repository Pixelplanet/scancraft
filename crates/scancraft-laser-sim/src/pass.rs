//! Reads a recorded laser pass (a `pass-<n>` folder) the way the app does: its calibration, the
//! factory laser model and its frames.

use scancraft_core::{SensorFrame, StereoRig};
use scancraft_driver::{LightSource, ScanConfig};
use scancraft_driver_revopoint::{offline, DeviceCalibration};
use scancraft_laser::metro::MetroModel;
use scancraft_laser::Pattern;
use std::path::{Path, PathBuf};
use std::sync::Arc;

pub struct Pass {
    folder: PathBuf,
    config: ScanConfig,
    pub calibration: Arc<DeviceCalibration>,
    pub rig: Arc<StereoRig>,
    /// The factory model the code under test pairs lines with.
    pub model: MetroModel,
    pub pattern: Pattern,
}

impl Pass {
    pub fn open(folder: &Path) -> Result<Self, String> {
        let read = |p: PathBuf| std::fs::read(&p).map_err(|e| format!("{}: {e}", p.display()));
        let rec: serde_json::Value = serde_json::from_slice(&read(folder.join("capture.json"))?).map_err(|e| e.to_string())?;
        let names: Vec<String> = serde_json::from_value(rec["calibration"].clone()).map_err(|e| e.to_string())?;
        let mut files = Vec::new();
        for n in names {
            let bytes = read(folder.join("calibration").join(&n))?;
            files.push((n, bytes));
        }
        let config: ScanConfig = serde_json::from_value(rec["scan_config"].clone()).map_err(|e| e.to_string())?;
        let pattern = match config.light {
            LightSource::CrossLines => Pattern::Cross,
            LightSource::SingleLine => Pattern::Single,
            _ => return Err("not a laser line pass".into()),
        };
        let calibration = Arc::new(offline::calibration_from_files(&files)?);
        let rig = calibration.blue_rig().ok_or("the pass has no blue calibration")?;
        let blue = calibration.blue.as_ref().ok_or("the pass has no blue calibration")?;
        let model = MetroModel::parse(&blue.metro_extra).map_err(|e| e.to_string())?;
        Ok(Self { folder: folder.to_path_buf(), config, calibration, rig, model, pattern })
    }

    /// Frames in recorded order; `each` returns `false` to stop.
    pub fn frames(&self, each: impl FnMut(SensorFrame) -> bool) -> Result<usize, String> {
        let raw = self.folder.join("raw.bin");
        let main = std::fs::File::open(&raw).map_err(|e| format!("{}: {e}", raw.display()))?;
        offline::decode_recording(&self.config, self.calibration.clone(), std::io::BufReader::new(main), None::<std::fs::File>, each)
    }
}
