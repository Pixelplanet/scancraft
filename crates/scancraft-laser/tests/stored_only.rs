//! A dot-tracked pass (Feature / Color on the lines + dots stream) never calibrates the laser
//! planes from its own frames: without stored planes it gives no line points, calibrates nothing
//! and writes nothing to the per-scanner cache (review F1, 2026-12-27). Its planes come from a
//! Marker pass, which calibrates them from markers.
//!
//! One test in this file: it sets `LOCALAPPDATA`, which is process-wide.

use scancraft_core::frame::*;
use scancraft_laser::{chains, stereo, FrameLines, LaserLineDepth, Pattern, PlanesOrigin};
use std::sync::Arc;

fn rig() -> StereoRig {
    StereoRig {
        width: 640,
        height: 512,
        intrinsics: PinholeIntrinsics { fx: 600.0, fy: 600.0, cx: 320.0, cy: 256.0 },
        baseline_mm: 50.0,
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

/// One left chain and `n` candidates on it, all of the positive-slope family: a calibration from
/// them can never fill both families, so even the old online path never finishes one here.
fn lines(n: usize, rig: &StereoRig) -> FrameLines {
    let chain = chains::Chain { points: vec![(100.0, 100.0), (100.0, 200.0)], slope: 0.5, raw: vec![(100.0, 100.0), (100.0, 200.0)] };
    let candidates = (0..n)
        .map(|k| stereo::Candidate {
            left: 0,
            right: 0,
            points: (0..10).map(|i| glam::Vec3::new(i as f32, 0.0, 300.0 + k as f32)).collect(),
            pixels: (0..10).map(|i| (100.0 + i as f32, 100.0 + i as f32)).collect(),
        })
        .collect();
    FrameLines { left: vec![chain], right: vec![], candidates, geometry: stereo::Rectified::from_rig(rig), stats: Default::default() }
}

#[test]
fn a_dot_tracked_pass_never_calibrates_or_saves_its_own_planes() {
    let root = std::env::temp_dir().join(format!("scancraft-laser-stored-only-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    std::env::remove_var(scancraft_laser::PLANES_ENV);
    std::env::set_var("LOCALAPPDATA", &root);
    let rig = Arc::new(rig());

    // Stored planes only, and none in the cache: what pipeline_with builds for Cross Lines +
    // Feature / Color (LaserPlanesChoice::StoredOnly).
    let mut depth = LaserLineDepth::new(Pattern::Cross);
    depth.require_stored_planes();
    for i in 1..=120u64 {
        let f = frame(i, &rig);
        let out = depth.process_prepared(&f, lines(5, &rig)).expect("a frame with an IR pair");
        assert!(out.cloud.is_empty(), "frame {i}: no line points without stored planes");
    }
    assert!(depth.planes().is_none(), "nothing was calibrated from the pass's own frames");
    assert_eq!(depth.origin(), &PlanesOrigin::Unknown, "the session records no planes, so a replay gives no points too");
    assert!(depth.calibrating(), "the app shows the wait-for-a-Marker-pass message meanwhile");
    assert!(!depth.lines_too_faint(), "no calibration runs, so the lines cannot be too faint for it");
    let cache = scancraft_laser::planes_cache_file(Pattern::Cross, &rig).unwrap();
    assert!(!cache.exists(), "nothing was written to the per-scanner cache");

    // The same frames without the rule: the old behaviour, which calibrated online from all
    // pairings (and saved the set to the cache when one came out).
    let mut plain = LaserLineDepth::new(Pattern::Cross);
    for i in 1..=120u64 {
        let f = frame(i, &rig);
        plain.process_prepared(&f, lines(5, &rig)).expect("a frame with an IR pair");
    }
    assert_eq!(plain.origin(), &PlanesOrigin::Online, "without the rule the session calibrates online");
    assert!(plain.lines_too_faint(), "without the rule the faint-line warning fires");

    // Stored planes are used as they are: a set in the cache is read at the first frame.
    let fans = {
        let centre = glam::Vec3::new(25.0, -2.0, 0.0);
        let mut planes = Vec::new();
        for family in [-1i8, 1] {
            let e1 = glam::Vec3::new(0.86, -0.51 * family as f32, 0.0).normalize();
            for k in 0..12 {
                let a = (k as f32 - 5.5) * 0.03;
                let n = (e1 * a.cos() + glam::Vec3::Z * a.sin()).normalize();
                planes.push(scancraft_laser::planes::LaserPlane { normal: n.to_array(), offset: n.dot(centre), family, support: 20 });
            }
        }
        scancraft_laser::planes::LaserPlaneSet { planes }
    };
    std::fs::create_dir_all(cache.parent().unwrap()).unwrap();
    std::fs::write(&cache, serde_json::to_string(&fans).unwrap()).unwrap();
    let mut stored = LaserLineDepth::new(Pattern::Cross);
    stored.require_stored_planes();
    stored.process_prepared(&frame(1, &rig), lines(5, &rig)).expect("a frame with an IR pair");
    assert_eq!(stored.planes(), Some(&fans), "the stored planes are used");
    assert!(matches!(stored.origin(), PlanesOrigin::Cache(_)));
    assert!(!stored.calibrating());
    let _ = std::fs::remove_dir_all(&root);
}
