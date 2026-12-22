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
        HybridStereoDepth { params: self.0.clone() }.process(frame).map(crate::PreparedGeometry::Stereo)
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
            crate::PreparedGeometry::Stereo(geometry) => Some(geometry),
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
