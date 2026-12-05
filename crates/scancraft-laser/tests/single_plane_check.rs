//! A stored single-line plane that misses the scanner (calibrated from start-up frames that showed
//! only markers) is thrown away at the first frame and calibrated again; a good one is kept.
//!
//! One test in this file: it sets `LOCALAPPDATA`, which is process-wide.

use scancraft_core::frame::*;
use scancraft_laser::planes::{LaserPlane, LaserPlaneSet};
use scancraft_laser::{planes_cache_file, single_plane_plausible, LaserLineDepth, Pattern, PlanesOrigin};
use std::sync::Arc;

fn rig() -> StereoRig {
    StereoRig {
        width: 640,
        height: 512,
        intrinsics: PinholeIntrinsics { fx: 600.0, fy: 600.0, cx: 320.0, cy: 256.0 },
        baseline_mm: 118.6,
        disparity_offset_px: 0.0,
        calibration_set: "blue".into(),
        rectification: None,
    }
}

fn frame(i: u64, rig: &Arc<StereoRig>) -> SensorFrame {
    let img = || RgbImage { width: 640, height: 512, channels: 1, data: vec![0; 640 * 512] };
    let mut f = SensorFrame::new(i, i * 100);
    f.ir = Some(IrImages { left: img(), right: Some(img()), rectified: true, rig: Some(rig.clone()) });
    f
}

fn set(normal: [f32; 3], offset: f32) -> LaserPlaneSet {
    LaserPlaneSet { planes: vec![LaserPlane { normal, offset, family: 0, support: 100 }] }
}

#[test]
fn a_stored_single_plane_that_misses_the_scanner_is_calibrated_again() {
    // The POP 4's measured plane (between the cameras) and the wrong one found in the cache.
    let good = set([-0.99977, 0.0213, -0.0003], -59.27);
    let bad = set([-0.985, 0.084, -0.149], -122.2);
    assert!(single_plane_plausible(&good, 118.6));
    assert!(!single_plane_plausible(&bad, 118.6));
    assert!(!single_plane_plausible(&LaserPlaneSet::default(), 118.6));

    let root = std::env::temp_dir().join(format!("scancraft-laser-single-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    std::env::remove_var(scancraft_laser::PLANES_ENV);
    std::env::set_var("LOCALAPPDATA", &root);
    let rig = Arc::new(rig());
    let path = planes_cache_file(Pattern::Single, &rig).unwrap();
    std::fs::create_dir_all(path.parent().unwrap()).unwrap();

    std::fs::write(&path, serde_json::to_string(&bad).unwrap()).unwrap();
    let mut live = LaserLineDepth::new(Pattern::Single);
    live.process(&frame(1, &rig)).unwrap();
    assert!(live.planes().is_none(), "the wrong stored plane was used");
    assert_eq!(live.origin(), &PlanesOrigin::Online);
    assert_eq!(live.start_planes(), None);

    std::fs::write(&path, serde_json::to_string(&good).unwrap()).unwrap();
    let mut live = LaserLineDepth::new(Pattern::Single);
    live.process(&frame(1, &rig)).unwrap();
    assert_eq!((live.planes(), live.origin()), (Some(&good), &PlanesOrigin::Cache(path.clone())));
    let _ = std::fs::remove_dir_all(&root);
}
