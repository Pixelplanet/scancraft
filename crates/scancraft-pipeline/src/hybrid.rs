//! Depth source for Hybrid HD: speckle + phase-shifted fringe stereo on the host
//! (`scancraft-hybrid`, `docs/protocol/hybrid.md`).

use crate::{DepthSource, FrameFill, FrameGeometry};
use scancraft_core::{BackProjection, DepthMap, FringeImages, RgbImage, SensorFrame, StereoRig};
pub use scancraft_hybrid::DotFill;
use scancraft_hybrid::{hybrid_depth_pending, movement::{Doubtful, Movement}, HybridParams, PendingFill};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

pub struct HybridStereoDepth {
    params: HybridParams,
    /// What the last frame's fill is made from ([`DepthSource::take_fill`]).
    rest: Option<Rest>,
    /// When the last frame was taken and how it moved ([`Movement::doubtful`]).
    before: Option<(u64, Movement)>,
    /// The last frame needed its filled depth image ([`DepthSource::object_geometry`]), so the frame pool
    /// makes the next ones right away.
    cut: bool,
    fill_all: Arc<AtomicBool>,
}

/// A frame's geometry for tracking and fusion (pixels the fringes place), and what else came of it.
pub(crate) type HybridGeometry = (FrameGeometry, Option<Rest>, Option<Movement>);

/// The pixels too faint for the fringes to place one by one: fused, not tracked on.
pub struct Rest {
    pending: PendingFill,
    /// The depth image with them in it, once it is made.
    filled: Option<DepthMap>,
    /// Where the frame's movement is not known well enough: nothing there is used.
    doubtful: Option<Doubtful>,
}

impl Rest {
    fn filled(&mut self, (left, right, fringes, rig): Pictures, params: &HybridParams) -> DepthMap {
        let mut filled = self.filled.take().unwrap_or_else(|| self.pending.depth(left, right, fringes, rig, params));
        self.doubtful.iter().for_each(|d| d.drop_from(&mut filled));
        filled
    }
}

type Pictures<'a> = (&'a RgbImage, &'a RgbImage, Option<&'a FringeImages>, &'a StereoRig);

fn pictures(frame: &SensorFrame) -> Option<Pictures<'_>> {
    let ir = frame.ir.as_ref().filter(|ir| ir.rectified)?;
    Some((&ir.left, ir.right.as_ref()?, frame.fringes.as_ref(), ir.rig.as_ref()?))
}

impl HybridStereoDepth {
    pub fn new(min_mm: f32, max_mm: f32) -> Self {
        Self { params: HybridParams { min_mm, max_mm, ..HybridParams::default() }, rest: None, before: None, cut: false, fill_all: Arc::default() }
    }

    /// What pixels without a usable fringe phase give ([`crate::PipelineOptions::hybrid_dots`]).
    pub fn with_dot_fill(mut self, dot_fill: DotFill) -> Self {
        self.params.dot_fill = dot_fill;
        self
    }

    /// Whether the fringes are looked for where the movement took them ([`crate::PipelineOptions::hybrid_movement`]).
    pub fn with_movement(mut self, follow: bool) -> Self {
        self.params.follow_movement = follow;
        self
    }

    /// The frame's geometry without the parts whose movement does not fit the frame before; keeps
    /// what goes with it.
    fn keep(&mut self, frame: &SensorFrame, (mut geometry, mut rest, movement): HybridGeometry) -> Option<FrameGeometry> {
        self.fill_all.store(std::mem::take(&mut self.cut), Ordering::Relaxed);
        if let Some(movement) = movement {
            let before = self.before.as_ref().and_then(|(ms, m)| Some((m, frame.timestamp_ms.checked_sub(*ms)?)));
            let doubtful = movement.doubtful(before);
            self.before = Some((frame.timestamp_ms, movement));
            if let Some(doubtful) = doubtful {
                let mut depth = geometry.depth.take()?;
                doubtful.drop_from(&mut depth);
                geometry = placed(depth, &self.params)?;
                rest.iter_mut().for_each(|r| r.doubtful = Some(doubtful.clone()));
            }
        }
        self.rest = rest;
        Some(geometry)
    }
}

fn placed(depth: DepthMap, params: &HybridParams) -> Option<FrameGeometry> {
    let cloud = depth.to_point_cloud(params.min_mm, params.max_mm);
    (!cloud.is_empty()).then(|| FrameGeometry { cloud, depth: Some(depth), depth_cropped: false })
}

/// `fill`: make the filled depth image right away.
fn geometry(frame: &SensorFrame, params: &HybridParams, fill: bool) -> Option<HybridGeometry> {
    let images = pictures(frame)?;
    let stereo = scancraft_core::prof::span("hybrid.stereo");
    let (depth, pending, movement) = hybrid_depth_pending(images.0, images.1, images.2, images.3, params);
    let rest = pending.map(|pending| {
        let filled = fill.then(|| pending.depth(images.0, images.1, images.2, images.3, params));
        Rest { pending, filled, doubtful: None }
    });
    drop(stereo);
    let _cloud = scancraft_core::prof::span("hybrid.cloud");
    Some((placed(depth, params)?, rest, movement))
}

struct HybridPrepare(HybridParams, Arc<AtomicBool>);

impl crate::GeometryPreparer for HybridPrepare {
    fn prepare(&self, frame: &SensorFrame) -> Option<crate::PreparedGeometry> {
        // The hierarchical matcher already keeps scratch buffers per thread.
        Some(crate::PreparedGeometry::StereoFilled(geometry(frame, &self.0, self.1.load(Ordering::Relaxed))))
    }
}

impl DepthSource for HybridStereoDepth {
    fn name(&self) -> &'static str {
        "hybrid speckle + fringe stereo"
    }

    fn preparer(&self, _: bool) -> Option<Box<dyn crate::GeometryPreparer>> {
        Some(Box::new(HybridPrepare(self.params.clone(), self.fill_all.clone())))
    }

    fn process_prepared(&mut self, frame: &SensorFrame, work: crate::PreparedGeometry) -> Option<FrameGeometry> {
        // (A frame without geometry has no rest either, least of all that of the one before.)
        self.rest = None;
        match work {
            crate::PreparedGeometry::StereoFilled(geometry) => self.keep(frame, geometry?),
            _ => self.process(frame),
        }
    }

    fn take_fill(&mut self, frame: &SensorFrame) -> Option<FrameFill> {
        let mut rest = self.rest.take()?;
        let (left, right, fringes, rig) = pictures(frame)?;
        // (Its own copies: the frame may be gone when it is worked out.)
        let (left, right, fringes, rig, params) = (left.clone(), right.clone(), fringes.cloned(), rig.clone(), self.params.clone());
        Some(Box::new(move || {
            let filled = rest.filled((&left, &right, fringes.as_ref(), &rig), &params);
            filled.to_point_cloud_of(&BackProjection::new(params.min_mm, params.max_mm), |i| rest.pending.adds(i))
        }))
    }

    fn cuts_objects(&self) -> bool {
        true
    }

    fn object_geometry(&mut self, frame: &SensorFrame, geometry: FrameGeometry, cut: crate::ObjectCut) -> Option<(FrameGeometry, DepthMap)> {
        self.cut = true;
        let whole = match (self.rest.take(), pictures(frame)) {
            (Some(mut rest), Some(images)) => rest.filled(images, &self.params),
            _ => geometry.depth?,
        };
        Some((placed(cut(&whole)?, &self.params)?, whole))
    }

    fn process(&mut self, frame: &SensorFrame) -> Option<FrameGeometry> {
        self.rest = None;
        self.keep(frame, geometry(frame, &self.params, false)?)
    }
}

#[cfg(test)]
mod tests {
    use super::DotFill;
    use crate::{pipeline_with, DepthSource, FrameGeometry, PreparedGeometry};
    use glam::Vec3;
    use scancraft_core::{DepthMap, FringeImages, IrImages, PinholeIntrinsics, Point3D, PointCloud, RgbImage, SensorFrame, StereoRig, Transform};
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
        /// How often the fill was asked for (it copies the frame's pictures).
        asked: Arc<std::sync::atomic::AtomicUsize>,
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
        fn take_fill(&mut self, _: &SensorFrame) -> Option<crate::FrameFill> {
            self.asked.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            let mut fill = PointCloud::new();
            for (i, j) in (0..if self.fill { 80 } else { 0 }).flat_map(|i| (0..80).map(move |j| (i, j))) {
                fill.push(Point3D::new([i as f32 - 40.0, 300.0, j as f32 + 60.0]).with_normal([0.0, -1.0, 0.0]));
            }
            Some(Box::new(|| fill))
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
        let asked = Arc::<std::sync::atomic::AtomicUsize>::default();
        let (plain, surface, none) = run_wavy(Wavy { fill: false, masks: false, asked: asked.clone() });
        assert!((plain[7].translation.x - 7.0 * STEP_MM).abs() < 0.3, "the test scene is tracked: {}", plain[7].translation);
        assert_eq!(none, 0);
        let (poses, same, filled) = run_wavy(Wavy { fill: true, masks: false, asked: asked.clone() });
        assert_eq!(poses, plain, "the fill says the scanner stands still, and is not asked");
        assert_eq!(same, surface);
        assert!(filled > 2000, "{filled} points of the fill were fused");
        // The live object mask was not applied to the fill: nothing of it may slip past the mask.
        assert!(asked.swap(0, std::sync::atomic::Ordering::Relaxed) > 0);
        let (_, masked, filled) = run_wavy(Wavy { fill: true, masks: true, asked: asked.clone() });
        assert!(masked > 0);
        assert_eq!((filled, asked.load(std::sync::atomic::Ordering::Relaxed)), (0, 0));
    }

    #[test]
    fn a_frame_without_geometry_does_not_get_the_fill_of_the_one_before() {
        // Four phases of stripes 10 pixels wide, the right camera's shifted like the dots.
        let striped = |mut f: SensorFrame| {
            let image = |k: u32, shift: u32| {
                let grey = |i: u32| 100.0 + 60.0 * (std::f32::consts::TAU * ((i % W + shift) as f32 / 10.0 + k as f32 / 4.0)).cos();
                RgbImage { width: W, height: H, channels: 1, data: (0..W * H).map(|i| grey(i) as u8).collect() }
            };
            let shift = (FX * BASELINE_MM / 300.0).round() as u32;
            f.fringes = Some(FringeImages { left: (0..4).map(|k| image(k, 0)).collect(), right: (0..4).map(|k| image(k, shift)).collect() });
            f
        };
        for pooled in [false, true] {
            let mut source = super::HybridStereoDepth::new(200.0, 450.0).with_dot_fill(DotFill::FaintFringes);
            let preparer = source.preparer(false).unwrap();
            let mut see = |frame: &SensorFrame| {
                let seen = if pooled { source.process_prepared(frame, preparer.prepare(frame).unwrap()) } else { source.process(frame) };
                (seen.is_some(), source.rest.is_some())
            };
            assert_eq!(see(&striped(frame(Some(300.0)))), (true, true), "pooled {pooled}: the wall");
            assert_eq!(see(&frame(None)), (false, false), "pooled {pooled}: nothing in view");
        }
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

    /// A rectified rig like the POP 4's Hybrid HD one (the fringe matcher is proven on it in
    /// `scancraft-hybrid`'s tests).
    fn hybrid_rig() -> StereoRig {
        StereoRig {
            width: 320,
            height: 120,
            intrinsics: PinholeIntrinsics { fx: 742.28, fy: 742.28, cx: 160.0, cy: 60.0 },
            baseline_mm: 118.58,
            disparity_offset_px: 152.0,
            calibration_set: "test".into(),
            rectification: None,
        }
    }

    /// Renders one frame of a wall `z_of_s(s)` (s = mm along x at the surface, z = depth) seen by
    /// the rig sliding `slide` mm along x: a random dot texture and 4-step fringes attached to the
    /// surface (projector coordinate), the fringe modulation attenuated to 3% where `dark(s)`
    /// holds (dark paint: the fringes are unreadable, the dots still are). Returns the images and
    /// the true depth of each left-image column.
    fn render_slide(
        rig: &StereoRig,
        slide: f32,
        z_of_s: &impl Fn(f32) -> f32,
        dark: &impl Fn(f32) -> bool,
    ) -> (RgbImage, RgbImage, FringeImages, Vec<f32>) {
        use std::f32::consts::PI;
        let (w, h) = (rig.width as usize, rig.height as usize);
        // Surface coordinate s (mm along x at the surface) -> texture.
        let dots = |s: f32, y: usize| -> f32 {
            let mut z = ((s.floor() as i64 as u64) << 20 ^ y as u64).wrapping_add(0x9e3779b97f4a7c15);
            z = (z ^ (z >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
            let v = ((z ^ (z >> 31)) & 0xff) as f32;
            if v > 180.0 { 220.0 } else { 40.0 }
        };
        let fringe = |s: f32, k: usize| 100.0 + 60.0 * (2.0 * PI * s / 4.0 + PI / 2.0 * k as f32).cos();
        // For each rectified image, the surface coordinate seen at pixel x, by fixed-point
        // iteration of x = fx * X / Z + cx with X = s - slide (the scanner stands at `slide`).
        let k = rig.intrinsics;
        let surface_s = |x: usize, right: bool| -> f32 {
            let cx = if right { k.cx + rig.disparity_offset_px } else { k.cx };
            let mut s = slide;
            for _ in 0..40 {
                let z = z_of_s(s);
                s = (x as f32 - cx) * z / k.fx + slide + if right { rig.baseline_mm } else { 0.0 };
            }
            s
        };
        let mut left = RgbImage { width: w as u32, height: h as u32, channels: 1, data: vec![0; w * h] };
        let mut right = left.clone();
        let mut fl: Vec<RgbImage> = (0..4).map(|_| left.clone()).collect();
        let mut fr = fl.clone();
        let mut truth = vec![0.0f32; w];
        for x in 0..w {
            let (sl, sr) = (surface_s(x, false), surface_s(x, true));
            truth[x] = z_of_s(sl);
            for y in 0..h {
                left.data[y * w + x] = dots(sl, y) as u8;
                right.data[y * w + x] = dots(sr, y) as u8;
                for kk in 0..4 {
                    let (vl, vr) = (fringe(sl, kk), fringe(sr, kk));
                    fl[kk].data[y * w + x] = if dark(sl) { (100.0 + (vl - 100.0) * 0.03) as u8 } else { vl as u8 };
                    fr[kk].data[y * w + x] = if dark(sr) { (100.0 + (vr - 100.0) * 0.03) as u8 } else { vr as u8 };
                }
            }
        }
        (left, right, FringeImages { left: fl, right: fr }, truth)
    }

    #[test]
    fn a_fast_approach_is_followed_from_the_second_picture_on() {
        // 5 mm nearer every 47 ms; the fringes are older than the dots, so they see the wall farther away.
        let rig = Arc::new(hybrid_rig());
        let z = |i: u64| 320.0 - 5.0 * i as f32;
        let picture = |i: u64| {
            let (left, right, ..) = render_slide(&rig, 0.0, &|_| z(i), &|_| false);
            let (.., fringes, _) = render_slide(&rig, 0.0, &|_| z(i) + 5.0 * scancraft_hybrid::movement::GAP_MS / 47.0, &|_| false);
            let mut f = SensorFrame::new(i, 1000 + 47 * i);
            f.ir = Some(IrImages { left, right: Some(right), rectified: true, rig: Some(rig.clone()) });
            f.fringes = Some(fringes);
            f
        };
        for pooled in [false, true] {
            let mut source = super::HybridStereoDepth::new(200.0, 450.0).with_dot_fill(DotFill::WeakFringes).with_movement(true);
            let preparer = source.preparer(false).unwrap();
            let mut run = |f: &SensorFrame| if pooled { let work = preparer.prepare(f).unwrap(); source.process_prepared(f, work) } else { source.process(f) };
            assert!(run(&picture(0)).is_none(), "nothing says yet which way the scanner goes");
            for i in 1..4 {
                let g = run(&picture(i)).unwrap_or_else(|| panic!("picture {i} is dropped"));
                let depth = g.depth.unwrap();
                let mut seen: Vec<f32> = (8..112).flat_map(|y| (160..300).map(move |x| (x, y))).filter_map(|(x, y)| depth.get_depth_mm(x, y)).collect();
                seen.sort_by(f32::total_cmp);
                let (n, mid) = (seen.len(), seen[seen.len() / 2]);
                assert!(n > 10_000 && (mid - z(i) - 3.2).abs() < 0.2, "picture {i}: {n} px at {mid} mm, the fringes saw {}", z(i) + 3.2);
            }
            // After a long pause the picture stands alone again.
            let mut late = picture(4);
            late.timestamp_ms += 2000;
            assert!(run(&late).is_none());
        }
    }

    /// One end-to-end Hybrid HD pass over a synthetic IR pair with a dark patch: the dots fill
    /// the patch (through `process` and through `process_prepared`), with the surface's depth,
    /// the fringe surface is unchanged where it is seen, and a rebuild from the keyframes is bit
    /// for bit the live model.
    #[test]
    fn hybrid_hd_with_dots_fills_the_dark_patch_end_to_end_and_a_rebuild_matches() {
        let rig = hybrid_rig();
        let z_of_s = |s: f32| 300.0 + 5.0 * (s / 9.0).sin() + 0.05 * s;
        let dark = |s: f32| (10.0..30.0).contains(&s);
        const STEP: f32 = 4.0; // above the 3 mm keyframe gate: every frame is fused and stored
        let frames: Vec<(SensorFrame, Vec<f32>)> = (0..6u64)
            .map(|k| {
                let (left, right, fringes, truth) = render_slide(&rig, STEP * k as f32, &z_of_s, &dark);
                let mut f = SensorFrame::new(k, 1000 + 100 * k);
                f.ir = Some(IrImages { left, right: Some(right), rectified: true, rig: Some(Arc::new(rig.clone())) });
                f.fringes = Some(fringes);
                (f, truth)
            })
            .collect();
        let config = ScanConfig { light: LightSource::HybridHd, tracking: TrackingMode::Feature, ..Default::default() };
        let options = |dots: DotFill| crate::PipelineOptions { hybrid_dots: dots, ..Default::default() };
        let rules = || {
            let mut c = scancraft_slam::TrackerConfig::default();
            c.noise.surface = c.noise.surface.clone().one_layer();
            c
        };
        let bits = |t: &Tracker| -> Vec<[u32; 7]> {
            t.fused_points()
                .into_iter()
                .map(|p| [p.position[0], p.position[1], p.position[2], p.normal[0], p.normal[1], p.normal[2], p.confidence].map(f32::to_bits))
                .collect()
        };
        let run = |dots: DotFill, prepared: bool| -> (Tracker, Vec<Transform>) {
            let mut pipe = pipeline_with(&config, 200.0, 450.0, &options(dots)).unwrap();
            let mut tracker = Tracker::with_config(rules());
            let preparer = prepared.then(|| pipe.preparer(false).unwrap());
            let mut poses = Vec::new();
            for (frame, _) in &frames {
                let status = match &preparer {
                    Some(p) => pipe.process_prepared(frame, p.prepare(frame).expect("the frame has geometry"), &mut tracker),
                    None => pipe.process(frame, &mut tracker),
                }
                .expect("a status");
                assert_ne!(status.state, scancraft_slam::TrackingState::Lost, "frame {} lost", frame.frame_index);
                poses.push(status.current_pose);
            }
            tracker.flush();
            (tracker, poses)
        };
        let (tracked, poses) = run(DotFill::WeakFringes, false);
        let (tracked_prepared, poses_prepared) = run(DotFill::WeakFringes, true);
        let (plain, poses_plain) = run(DotFill::Off, false);
        // `process` and `process_prepared` agree, and the fill never moves a pose.
        assert_eq!(poses, poses_prepared, "process and process_prepared agree");
        assert_eq!(poses, poses_plain, "the fill never moves a pose");
        assert_eq!(bits(&tracked), bits(&tracked_prepared), "process and process_prepared fuse the same model");
        for (k, pose) in poses.iter().enumerate() {
            assert!((pose.translation.x - STEP * k as f32).abs() < 1.0, "frame {k} tracked: {:?}", pose.translation);
        }
        // The dark patch is filled in both legs, where nothing else measured; without the dots
        // it is a hole.
        let in_patch = |t: &Tracker| {
            t.fused_points().iter().filter(|p| (13.0..27.0).contains(&p.position[0]) && (p.position[1] - 300.0).abs() < 40.0).count()
        };
        let (filled_a, filled_b, filled_c) = (in_patch(&tracked), in_patch(&tracked_prepared), in_patch(&plain));
        println!("patch points: process {filled_a}, prepared {filled_b}, dots off {filled_c}");
        assert!(filled_a > 500 && filled_b > 500, "the patch is filled in both legs");
        assert_eq!(filled_c, 0, "without the dots the patch is a hole");
        // What the fringes place does not depend on the fill: outside the patch (plus the merge
        // reach) the two runs fuse bit for bit the same points.
        let outside = |t: &Tracker| -> Vec<[u32; 7]> {
            t.fused_points()
                .into_iter()
                .filter(|p| !(5.0..35.0).contains(&p.position[0]))
                .map(|p| [p.position[0], p.position[1], p.position[2], p.normal[0], p.normal[1], p.normal[2], p.confidence].map(f32::to_bits))
                .collect()
        };
        assert!(!outside(&tracked).is_empty());
        assert_eq!(outside(&tracked), outside(&plain), "the fringe surface is unchanged where it is seen");
        // The fill's depth is the surface's, not the raw speckle match's scatter: the fill cloud
        // of one frame, taken from the depth source itself, against the rendered truth.
        let mut pipe = pipeline_with(&config, 200.0, 450.0, &options(DotFill::WeakFringes)).unwrap();
        let (frame, truth) = &frames[2];
        pipe.depth.process(frame).expect("geometry");
        let fill = pipe.depth.take_fill(frame).expect("dark paint")();
        // The same if the filled depth image is made right away, as for a cut-out object.
        for rule in [DotFill::WeakFringes, DotFill::FaintFringes] {
            let of = |early: bool| {
                let mut source = super::HybridStereoDepth::new(200.0, 450.0).with_dot_fill(rule);
                source.fill_all.store(early, std::sync::atomic::Ordering::Relaxed);
                let work = source.preparer(false).unwrap().prepare(frame).unwrap();
                let geometry = source.process_prepared(frame, work).unwrap();
                assert_eq!(source.rest.as_ref().unwrap().filled.is_some(), early);
                let fill = source.take_fill(frame).unwrap()();
                (geometry.depth.unwrap().data, fill.points)
            };
            assert!(of(false) == of(true), "{rule:?}");
            assert!(of(true).1.len() > 500, "{rule:?}");
        }
        let k = rig.intrinsics;
        let residuals: Vec<f32> = fill
            .points
            .iter()
            .map(|p| {
                let u = (p.position[0] / p.position[1] * k.fx + k.cx).round() as usize;
                p.position[1] - truth[u.min(truth.len() - 1)]
            })
            .collect();
        let mean = residuals.iter().sum::<f32>() / residuals.len().max(1) as f32;
        let std = (residuals.iter().map(|r| (r - mean).powi(2)).sum::<f32>() / residuals.len().max(1) as f32).sqrt();
        let mut sorted = residuals.clone();
        sorted.sort_by(f32::total_cmp);
        let pct = |q: f32| sorted[((sorted.len() as f32 * q) as usize).min(sorted.len() - 1)];
        println!(
            "fill depth: {} points, mean {mean:.3} mm, std {std:.3} mm (p50 {:.3}, p99 {:.3}, max {:.3})",
            residuals.len(),
            pct(0.5),
            pct(0.99),
            sorted.last().copied().unwrap_or(0.0)
        );
        assert!(residuals.len() > 500, "the patch gives fill points");
        // (Measured on this scene: with the plane fit std 0.23 mm, p99 0.40 mm; without it —
        // the raw speckle match — std 0.55 mm, p99 1.46 mm.)
        assert!(
            mean.abs() < 1.0 && std < 0.4 && pct(0.99) < 0.8,
            "the fill continues the surface (mean {mean:.3} mm, std {std:.3} mm, p99 {:.3} mm)",
            pct(0.99)
        );
        // A rebuild from the stored keyframes is bit for bit the live model.
        let restored = Tracker::from_keyframes(rules(), tracked.keyframes().iter().map(scancraft_slam::Keyframe::to_data).map(scancraft_slam::Keyframe::from_data).collect());
        assert_eq!(bits(&restored), bits(&tracked), "a rebuild matches the live model");
    }
}
