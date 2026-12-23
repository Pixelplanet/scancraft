//! Depth source for Hybrid HD: speckle + phase-shifted fringe stereo on the host
//! (`scancraft-hybrid`, `docs/protocol/hybrid.md`).

use crate::{DepthSource, FrameGeometry};
use scancraft_core::SensorFrame;
use scancraft_hybrid::{hybrid_depth, HybridParams};

pub struct HybridStereoDepth {
    pub params: HybridParams,
}

impl HybridStereoDepth {
    pub fn new(min_mm: f32, max_mm: f32) -> Self {
        Self { params: HybridParams { min_mm, max_mm, ..HybridParams::default() } }
    }
}

struct HybridPrepare(HybridParams);

impl crate::GeometryPreparer for HybridPrepare {
    fn prepare(&self, frame: &SensorFrame) -> Option<crate::PreparedGeometry> {
        // The hierarchical matcher already keeps scratch buffers per thread.
        Some(crate::PreparedGeometry::Stereo(HybridStereoDepth { params: self.0.clone() }.process(frame)))
    }
}

impl DepthSource for HybridStereoDepth {
    fn name(&self) -> &'static str {
        "hybrid speckle + fringe stereo"
    }

    fn preparer(&self, _: bool) -> Option<Box<dyn crate::GeometryPreparer>> {
        Some(Box::new(HybridPrepare(self.params.clone())))
    }

    fn process_prepared(&mut self, frame: &SensorFrame, work: crate::PreparedGeometry) -> Option<FrameGeometry> {
        match work {
            crate::PreparedGeometry::Stereo(geometry) => geometry,
            _ => self.process(frame),
        }
    }

    fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
        let ir = frame.ir.as_ref().filter(|ir| ir.rectified)?;
        let (right, rig) = (ir.right.as_ref()?, ir.rig.as_ref()?);
        let stereo = scancraft_core::prof::span("hybrid.stereo");
        let depth = hybrid_depth(&ir.left, right, frame.fringes.as_ref(), rig, &self.params);
        drop(stereo);
        let _cloud = scancraft_core::prof::span("hybrid.cloud");
        let cloud = depth.to_point_cloud(self.params.min_mm, self.params.max_mm);
        (!cloud.is_empty()).then(|| FrameGeometry { cloud, depth: Some(depth), depth_cropped: false })
    }
}

#[cfg(test)]
mod tests {
    use crate::{pipeline_with, PreparedGeometry};
    use scancraft_core::{IrImages, PinholeIntrinsics, RgbImage, SensorFrame, StereoRig};
    use scancraft_driver::{LightSource, ScanConfig, TrackingMode};
    use scancraft_slam::Tracker;
    use std::sync::Arc;

    const W: u32 = 320;
    const H: u32 = 240;
    const BASELINE_MM: f32 = 40.0;
    const FX: f32 = 300.0;

    /// A speckled wall `z_mm` away (a disparity in whole pixels), or no pattern at all.
    fn frame(z_mm: Option<f32>) -> SensorFrame {
        let mut seed = 5u32;
        let speckle: Vec<u8> = (0..W * H).map(|_| {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            (seed >> 24) as u8
        }).collect();
        let shift = z_mm.map_or(0, |z| (FX * BASELINE_MM / z).round() as u32);
        let image = |shift: u32| {
            let grey = |i: u32| if z_mm.is_some() { speckle[(i / W * W + (i % W + shift) % W) as usize] } else { 90 };
            RgbImage { width: W, height: H, channels: 1, data: (0..W * H).map(grey).collect() }
        };
        let rig = StereoRig {
            width: W,
            height: H,
            intrinsics: PinholeIntrinsics { fx: FX, fy: FX, cx: 160.0, cy: 120.0 },
            baseline_mm: BASELINE_MM,
            disparity_offset_px: 0.0,
            calibration_set: "test".into(),
            rectification: None,
        };
        let mut f = SensorFrame::new(1, 66);
        f.ir = Some(IrImages { left: image(0), right: Some(image(shift)), rectified: true, rig: Some(Arc::new(rig)) });
        f
    }

    #[test]
    fn a_frame_with_nothing_in_the_depth_window_is_matched_once() {
        for light in [LightSource::HybridHd, LightSource::VcselRapid] {
            let config = ScanConfig { light, tracking: TrackingMode::Feature, ..Default::default() };
            let pipeline = || pipeline_with(&config, 200.0, 450.0, &Default::default()).unwrap();
            let wall = frame(Some(300.0));
            assert!(pipeline().process(&wall, &mut Tracker::new()).is_some(), "{light:?}: the wall is surface");

            let mut pipe = pipeline();
            let prepared = pipe.preparer(false).unwrap().prepare(&frame(None)).expect("the pool matched the frame");
            assert!(matches!(prepared.geometry, Some(PreparedGeometry::Stereo(None))), "{light:?}: and found nothing");
            // Handed the wall with that result, the sequential stage gives nothing: it takes the
            // pool's word and does not match the images again.
            assert!(pipe.process_prepared(&wall, prepared, &mut Tracker::new()).is_none(), "{light:?}: matched again");
        }
    }
}
