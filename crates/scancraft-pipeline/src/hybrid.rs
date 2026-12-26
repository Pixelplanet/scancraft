//! Depth source for Hybrid HD: speckle + phase-shifted fringe stereo on the host
//! (`scancraft-hybrid`, `docs/protocol/hybrid.md`).

use crate::{DepthSource, FrameGeometry};
use scancraft_core::{BackProjection, DepthMap, PointCloud, SensorFrame};
pub use scancraft_hybrid::DotFill;
use scancraft_hybrid::{hybrid_depth_filled, HybridParams};

pub struct HybridStereoDepth {
    pub params: HybridParams,
    /// The last frame's surface that only the dots place ([`DepthSource::take_fill`]).
    fill: PointCloud,
    /// The last frame's depth image with that surface in it ([`DepthSource::object_geometry`]).
    filled: Option<DepthMap>,
}

impl HybridStereoDepth {
    pub fn new(min_mm: f32, max_mm: f32) -> Self {
        Self { params: HybridParams { min_mm, max_mm, ..HybridParams::default() }, fill: PointCloud::new(), filled: None }
    }

    /// What pixels without a usable fringe phase give ([`crate::PipelineOptions::hybrid_dots`]).
    pub fn with_dot_fill(mut self, dot_fill: DotFill) -> Self {
        self.params.dot_fill = dot_fill;
        self
    }
}

/// The frame's geometry for tracking and fusion (pixels the fringes place) and the surface that
/// only the dots place, which is fused but not tracked on, with the depth image of both.
fn geometry(frame: &SensorFrame, params: &HybridParams) -> Option<(FrameGeometry, PointCloud, Option<DepthMap>)> {
    let ir = frame.ir.as_ref().filter(|ir| ir.rectified)?;
    let (right, rig) = (ir.right.as_ref()?, ir.rig.as_ref()?);
    let stereo = scancraft_core::prof::span("hybrid.stereo");
    let (depth, filled) = hybrid_depth_filled(&ir.left, right, frame.fringes.as_ref(), rig, params);
    drop(stereo);
    let _cloud = scancraft_core::prof::span("hybrid.cloud");
    let cloud = depth.to_point_cloud(params.min_mm, params.max_mm);
    if cloud.is_empty() {
        return None;
    }
    let fill = filled.as_ref().map_or_else(PointCloud::new, |f| {
        f.to_point_cloud_of(&BackProjection::new(params.min_mm, params.max_mm), |i| depth.data[i] == 0)
    });
    Some((FrameGeometry { cloud, depth: Some(depth), depth_cropped: false }, fill, filled))
}

struct HybridPrepare(HybridParams);

impl crate::GeometryPreparer for HybridPrepare {
    fn prepare(&self, frame: &SensorFrame) -> Option<crate::PreparedGeometry> {
        // The hierarchical matcher already keeps scratch buffers per thread.
        Some(crate::PreparedGeometry::StereoFilled(geometry(frame, &self.0)))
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
            crate::PreparedGeometry::StereoFilled(geometry) => {
                let (geometry, fill, filled) = geometry?;
                (self.fill, self.filled) = (fill, filled);
                Some(geometry)
            }
            _ => self.process(frame),
        }
    }

    fn take_fill(&mut self) -> PointCloud {
        std::mem::take(&mut self.fill)
    }

    fn cuts_objects(&self) -> bool {
        true
    }

    fn object_geometry(&mut self, geometry: FrameGeometry, cut: crate::ObjectCut) -> Option<(FrameGeometry, DepthMap)> {
        let whole = self.filled.take().or(geometry.depth)?;
        let depth = cut(&whole)?;
        let cloud = depth.to_point_cloud(self.params.min_mm, self.params.max_mm);
        (!cloud.is_empty()).then(|| (FrameGeometry { cloud, depth: Some(depth), depth_cropped: false }, whole))
    }

    fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
        let (geometry, fill, filled) = geometry(frame, &self.params)?;
        (self.fill, self.filled) = (fill, filled);
        Some(geometry)
    }
}

#[cfg(test)]
mod tests {
    use crate::{pipeline_with, DepthSource, FrameGeometry, PreparedGeometry};
    use glam::Vec3;
    use scancraft_core::{DepthMap, IrImages, PinholeIntrinsics, Point3D, PointCloud, RgbImage, SensorFrame, StereoRig, Transform};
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

    /// A wavy surface in the world, seen by a scanner that slides along x, and beside it a patch
    /// that only the dots place, which claims the scanner stands still.
    struct Wavy {
        fill: bool,
        masks: bool,
    }

    const STEP_MM: f32 = 1.5;

    fn wavy(frame: &SensorFrame, x: std::ops::Range<i32>) -> PointCloud {
        let slide = STEP_MM * frame.frame_index as f32;
        let height = |x: f32, z: f32| 300.0 + 6.0 * (x / 9.0).sin() * (z / 11.0).cos();
        let mut cloud = PointCloud::new();
        for (i, j) in x.flat_map(|i| (-50..50).map(move |j| (i, j))) {
            let (x, z) = (i as f32, j as f32);
            let (dx, dz) = (height(x + 0.5, z) - height(x - 0.5, z), height(x, z + 0.5) - height(x, z - 0.5));
            cloud.push(Point3D::new([x - slide, height(x, z), z]).with_normal(Vec3::new(dx, -1.0, dz).normalize().to_array()));
        }
        cloud
    }

    impl DepthSource for Wavy {
        fn name(&self) -> &'static str {
            "wavy"
        }
        fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
            Some(FrameGeometry { cloud: wavy(frame, -60..60), ..Default::default() })
        }
        fn take_fill(&mut self) -> PointCloud {
            let mut fill = PointCloud::new();
            for (i, j) in (0..if self.fill { 80 } else { 0 }).flat_map(|i| (0..80).map(move |j| (i, j))) {
                fill.push(Point3D::new([i as f32 - 40.0, 300.0, j as f32 + 60.0]).with_normal([0.0, -1.0, 0.0]));
            }
            fill
        }
        fn splits_fusion(&self) -> bool {
            self.masks
        }
        fn cloud_of_depth(&self, _: &DepthMap) -> Option<PointCloud> {
            Some(wavy(&SensorFrame::new(0, 0), -20..20))
        }
    }

    /// The poses of eight frames, and how many surface points lie on the wavy part and on the fill.
    fn run_wavy(source: Wavy) -> (Vec<Transform>, usize, usize) {
        let masks = source.masks;
        let config = ScanConfig { light: LightSource::HybridHd, tracking: TrackingMode::Feature, ..Default::default() };
        let mut pipeline = pipeline_with(&config, 200.0, 450.0, &Default::default()).unwrap();
        pipeline.depth = Box::new(source);
        let mut rules = scancraft_slam::TrackerConfig::default();
        rules.noise.surface = rules.noise.surface.clone().one_layer();
        let mut tracker = Tracker::with_config(rules);
        let poses = (0..8).map(|i| {
            let frame = SensorFrame::new(i, 1000 + 100 * i);
            let status = if masks {
                pipeline.process_split(&frame, &DepthMap::new(1, 1, 1.0, vec![0]), &mut tracker)
            } else {
                pipeline.process(&frame, &mut tracker)
            };
            status.expect("a status").current_pose
        }).collect();
        let fused = tracker.fused_points();
        let on_fill = fused.iter().filter(|p| p.position[2] > 55.0).count();
        (poses, fused.len() - on_fill, on_fill)
    }

    #[test]
    fn what_only_the_dots_place_is_fused_but_never_moves_a_pose() {
        let (plain, surface, none) = run_wavy(Wavy { fill: false, masks: false });
        assert!((plain[7].translation.x - 7.0 * STEP_MM).abs() < 0.3, "the test scene is tracked: {}", plain[7].translation);
        assert_eq!(none, 0);
        let (poses, same, filled) = run_wavy(Wavy { fill: true, masks: false });
        assert_eq!(poses, plain, "the fill says the scanner stands still, and is not asked");
        assert_eq!(same, surface);
        assert!(filled > 2000, "{filled} points of the fill were fused");
        // The live object mask was not applied to the fill: nothing of it may slip past the mask.
        let (_, masked, filled) = run_wavy(Wavy { fill: true, masks: true });
        assert!(masked > 0);
        assert_eq!(filled, 0);
    }

    /// Eight frames of the wall: poses and fused points.
    fn follow(cut: Option<crate::ObjectCut>, pooled: bool, imu: bool) -> (Vec<Transform>, Vec<Point3D>) {
        let config = ScanConfig { light: LightSource::HybridHd, tracking: TrackingMode::Feature, ..Default::default() };
        let options = crate::PipelineOptions { hybrid_dots: super::DotFill::Off, ..Default::default() };
        let mut pipeline = pipeline_with(&config, 200.0, 450.0, &options).unwrap();
        assert!(pipeline.can_track_object());
        let preparer = pipeline.preparer(false).unwrap();
        let mut tracker = Tracker::new();
        let mut poses = Vec::new();
        for i in 0..8 {
            let mut frame = frame(Some(300.0));
            (frame.frame_index, frame.timestamp_ms) = (i, 1000 + 66 * i);
            if imu {
                // The scanner is waved about: 10 degrees a frame.
                frame.imu = Some(scancraft_core::ImuSample { timestamp_ms: frame.timestamp_ms, orientation: glam::Quat::from_rotation_z(0.17 * i as f32), ..Default::default() });
            }
            let prepared = pooled.then(|| preparer.prepare(&frame).unwrap());
            let status = match cut {
                Some(cut) => pipeline.process_object(&frame, prepared, cut, None, true, &mut tracker),
                None => pipeline.process(&frame, &mut tracker),
            };
            poses.push(status.expect("the wall is in view").current_pose);
        }
        (poses, tracker.fused_points())
    }

    #[test]
    fn an_object_cut_that_keeps_everything_changes_nothing() {
        let plain = follow(None, false, false);
        let everything: crate::ObjectCut = &|d| Some(d.clone());
        for pooled in [false, true] {
            let object = follow(Some(everything), pooled, false);
            assert_eq!(object.0, plain.0, "pooled {pooled}");
            assert!(object.1 == plain.1, "pooled {pooled}: the same points");
        }
        // The motion sensor sits in the scanner: it says nothing about an object turned by hand.
        assert_eq!(follow(Some(everything), false, true).0, plain.0);
    }

    #[test]
    fn nothing_off_the_object_is_tracked_or_fused() {
        let left_third = |d: &DepthMap| {
            let mut cut = d.clone();
            cut.data.iter_mut().enumerate().filter(|(i, _)| *i as u32 % W > W / 3).for_each(|(_, v)| *v = 0);
            Some(cut)
        };
        let (_, whole) = follow(None, false, false);
        let (_, points) = follow(Some(&left_third), true, false);
        assert!(points.len() * 5 < whole.len() * 2 && points.len() * 5 > whole.len(), "{} of {}", points.len(), whole.len());
        // The picture's left third, 300 mm away: x below (106 - 160) / 300 * 300 mm.
        assert!(points.iter().all(|p| p.position[0] < -50.0));

        // Without the object in view the tracker does not hear of the frame.
        let config = ScanConfig { light: LightSource::HybridHd, tracking: TrackingMode::Feature, ..Default::default() };
        let mut pipeline = pipeline_with(&config, 200.0, 450.0, &Default::default()).unwrap();
        let mut tracker = Tracker::new();
        let nothing: crate::ObjectCut = &|d| Some(DepthMap { data: vec![0; d.data.len()], ..d.clone() });
        assert!(pipeline.process_object(&frame(Some(300.0)), None, nothing, None, true, &mut tracker).is_none());
        assert!(tracker.fused_points().is_empty() && !tracker.has_model());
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
            assert!(matches!(prepared.geometry, Some(PreparedGeometry::Stereo(None) | PreparedGeometry::StereoFilled(None))), "{light:?}: and found nothing");
            // Handed the wall with that result, the sequential stage gives nothing: it takes the
            // pool's word and does not match the images again.
            assert!(pipe.process_prepared(&wall, prepared, &mut Tracker::new()).is_none(), "{light:?}: matched again");
        }
    }
}
