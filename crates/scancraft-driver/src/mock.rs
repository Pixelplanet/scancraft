use crate::traits::{ScannerDevice, ScannerDriver};
use crate::types::{
    DeviceInfo, DeviceParam, DeviceTransport, DiscoveredDevice, DriverError, ScanConfig,
    ScannerCapabilities,
};
use async_trait::async_trait;
use glam::{Mat3, Quat, Vec3};
use scancraft_core::{
    ColorCamera, ColorFrame, DepthMap, FringeImages, ImuSample, IrImages, PinholeIntrinsics, PreviewFrame,
    RgbImage, SensorFrame, Transform,
};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use tokio::sync::{broadcast, mpsc, watch};
use tokio::time::{interval, Duration};

mod mock_hybrid;

/// How far the simulated scanner orbits the desk scene per frame (0.7°: a full turn in ~45 s at
/// the simulator's ~11 fps). At 1.8° per frame the camera moved ~9 mm between frames and the
/// tracker kept reporting "Slow down", keeping only a few keyframes.
const ORBIT_STEP_RAD: f32 = 0.012;

/// Mock scanner driver generating synthetic multi-object scenes for development and CI testing.
pub struct MockDriver {
    /// Another device's mode table to report instead of the simulator's own (development).
    modes: Option<crate::modes::ModeSupport>,
}

impl MockDriver {
    pub fn new() -> Self {
        Self { modes: None }
    }

    /// Report `modes` instead of the simulator's own table. The simulated device then also starts
    /// those modes (it streams its synthetic frames under the requested name), which is what the
    /// app's `--mock-modes pop4` needs; the honest default still refuses undeclared modes.
    pub fn with_mode_support(modes: crate::modes::ModeSupport) -> Self {
        Self { modes: Some(modes) }
    }
}

impl Default for MockDriver {
    fn default() -> Self {
        Self::new()
    }
}

#[async_trait]
impl ScannerDriver for MockDriver {
    fn id(&self) -> &'static str {
        "mock"
    }

    fn name(&self) -> &'static str {
        "ScanCraft Simulated Virtual Scanner"
    }

    async fn discover(&self) -> Result<Vec<DiscoveredDevice>, DriverError> {
        let virt_transport = DeviceTransport::Virtual {
            name: "simulated_scanner_0".to_string(),
        };
        Ok(vec![DiscoveredDevice {
            driver_id: "mock".to_string(),
            model_name: "ScanCraft Virtual Pro 3D".to_string(),
            serial_number: "SIM-SCAN-001".to_string(),
            available_transports: vec![virt_transport.clone()],
            selected_transport: virt_transport,
        }])
    }

    async fn connect(&self, transport: &DeviceTransport) -> Result<Box<dyn ScannerDevice>, DriverError> {
        let device = MockDevice::new(transport.clone());
        Ok(Box::new(match &self.modes {
            Some(modes) => device.with_mode_support(modes.clone()),
            None => device,
        }))
    }

    /// The simulator's connect has two stages (nothing to read from a device).
    async fn connect_with_progress(
        &self,
        transport: &DeviceTransport,
        progress: Option<crate::events::ProgressSink>,
    ) -> Result<Box<dyn ScannerDevice>, DriverError> {
        let report = crate::events::Progress::new(progress.clone());
        report.report(crate::events::StartStage::Connecting { link: "a simulated link".into() });
        let mut device = self.connect(transport).await?;
        device.set_progress(progress);
        report.report(crate::events::StartStage::Connected);
        Ok(device)
    }
}

pub struct MockDevice {
    info: DeviceInfo,
    capabilities: ScannerCapabilities,
    streaming: Arc<AtomicBool>,
    preview_streaming: Arc<AtomicBool>,
    scan_stop: Option<watch::Sender<bool>>,
    paused: Arc<AtomicBool>,
    imu_tx: broadcast::Sender<ImuSample>,
    /// Where the next scan is recorded (`set_recording`), and what the running one records to.
    recording: Option<crate::recording::RecordingTarget>,
    recording_files: Vec<std::path::PathBuf>,
    motion: MockMotion,
    /// Tests: the frame stream ends by itself after this many frames, as a device error does
    /// (no Stop, the frame channel just closes).
    fail_after_frames: Option<u64>,
    /// Tests: mirrors whether a scan stream was opened and not stopped since (`with_stream_probe`).
    stream_probe: Option<Arc<AtomicBool>>,
    /// Tests: the last frame index sent, carried into the next scan stream
    /// (`with_continuing_orbit`).
    orbit_frames: Option<Arc<std::sync::atomic::AtomicU64>>,
    /// Tests: subtracted from the orbit counter to make the frame number a stream sends
    /// (`with_frame_number_offset`): the numbers restart while the device clock and the scene
    /// carry on, as a real driver's do (it numbers frames from the start of each stream).
    number_offset: Option<Arc<std::sync::atomic::AtomicU64>>,
    /// Tests: how many frames a scan stream may have sent (`with_pace`).
    pace: Option<Arc<std::sync::atomic::AtomicU64>>,
    /// Where the stages of stream starts go (`set_progress`).
    progress: crate::events::Progress,
    /// Tests: the scanner buttons, when a test asked for them (`with_keys`); the simulator has none.
    keys: Option<broadcast::Sender<crate::events::ScannerKey>>,
}

/// One rendered synthetic multi-object view from [`MockDevice::render_synthetic_frame`].
#[derive(Debug, Clone)]
pub struct SyntheticFrame {
    pub depth: DepthMap,
    pub ir: RgbImage,
    pub color: ColorFrame,
    pub sensor_pose: Transform,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SceneMaterial {
    Turntable,
    Vase,
    Canister,
    Block,
    /// The static table the turntable stands on (turntable scene only).
    Table,
    /// The static table's top with marker stickers on it ([`MockMotion::table_markers`]).
    MarkedTable,
    /// Static clutter in the world frame ([`MockMotion::static_clutter`]): a box and a rim arc
    /// that never turn with the turntable.
    Clutter,
}

#[derive(Clone, Copy, Debug)]
struct RayHit {
    t: f32,
    /// Hit point in the frame of what was hit (the turntable's for everything turning with it):
    /// texture and marker stickers are looked up here.
    pos: Vec3,
    /// Surface normal in the world (lighting is fixed in the world).
    normal: Vec3,
    material: SceneMaterial,
}

struct CameraRig {
    width: u32,
    height: u32,
    intrinsics: PinholeIntrinsics,
    sensor_pose: Transform,
    rot_mat: Mat3,
    color_camera: Arc<ColorCamera>,
    color_origin: Vec3,
    pop4_geometry: bool,
}

/// Baseline of the simulated rectified IR pair, mm, and the right camera's principal point offset
/// (`cx_right - cx_left`), px.
pub const MOCK_BASELINE_MM: f32 = 50.0;
pub const MOCK_RIGHT_CX_OFFSET: f32 = 2.0;

/// Camera elevation above the turntable plane in the orbiting (handheld) and turntable scenes.
const ORBIT_ELEVATION_DEG: f32 = 22.0;
const TURNTABLE_ELEVATION_DEG: f32 = 30.0;
/// The turntable scene is seen from 330 mm, so all of it lies inside the POP 4 Full-field depth
/// window (250-500 mm, which the app applies for this mode): a near limit cutting through the
/// turning objects is an edge fixed to the sensor and pulls tracking towards "no motion" (3.7 %
/// too little turn measured at 280 mm, 2026-11-28).
const TURNTABLE_DISTANCE_MM: f32 = 330.0;

impl CameraRig {
    fn new(width: u32, height: u32, yaw_rad: f32) -> Self {
        Self::looking(width, height, yaw_rad, ORBIT_ELEVATION_DEG, 280.0)
    }

    fn looking(width: u32, height: u32, yaw_rad: f32, elevation_deg: f32, dist: f32) -> Self {
        // Focus at mid-height of the turntable scene (~44 mm above z = 0).
        let target = Vec3::new(0.0, 0.0, 44.0);
        let elev = elevation_deg.to_radians();
        let cos_e = elev.cos();
        let sin_e = elev.sin();
        let (sin_y, cos_y) = yaw_rad.sin_cos();

        let cam_pos = target + Vec3::new(dist * cos_e * sin_y, -dist * cos_e * cos_y, dist * sin_e);
        let fwd = (target - cam_pos).normalize();
        let right = fwd.cross(Vec3::Z).normalize();
        let up = right.cross(fwd).normalize();

        // Scanner axes: +X right, +Y forward, +Z up.
        let rot_mat = Mat3::from_cols(right, fwd, up);
        let sensor_pose = Transform::from_rotation_translation(Quat::from_mat3(&rot_mat), cam_pos);

        // ~0.42 mm per pixel at 275 mm for 640 px width, scaled cleanly to other widths.
        let focal = (width as f32) * (275.0 / 0.42) / 640.0;
        let intrinsics = PinholeIntrinsics {
            fx: focal,
            fy: focal,
            cx: width as f32 * 0.5,
            cy: height as f32 * 0.5,
        };
        let color_camera = Arc::new(ColorCamera {
            width,
            height,
            intrinsics,
            distortion: [0.0; 5],
            rotation: Mat3::IDENTITY,
            translation: Vec3::new(-12.0, 0.0, 0.0),
        });
        let color_origin = sensor_pose.transform_point3(color_camera.color_to_sensor(Vec3::ZERO));

        Self {
            width,
            height,
            intrinsics,
            sensor_pose,
            rot_mat,
            color_camera,
            color_origin,
            pop4_geometry: false,
        }
    }

    /// The POP 4's stream geometry for the still-background notice's integration tests: depth
    /// 640x512 at fx = fy = 742.278, colour 1280x1024 at fx = fy = 1564.9022. Principal points
    /// stay centred and the colour extrinsic stays the mock's, so this changes the projection
    /// scale without moving the scene in the view.
    fn use_pop4_geometry(&mut self) {
        self.pop4_geometry = true;
        self.intrinsics = PinholeIntrinsics { fx: 742.278, fy: 742.278, cx: 320.0, cy: 256.0 };
        self.color_camera = Arc::new(ColorCamera {
            width: 1280,
            height: 1024,
            intrinsics: PinholeIntrinsics { fx: 1564.9022, fy: 1564.9022, cx: 640.0, cy: 512.0 },
            distortion: [0.0; 5],
            rotation: Mat3::IDENTITY,
            translation: self.color_camera.translation,
        });
        self.color_origin = self.sensor_pose.transform_point3(self.color_camera.color_to_sensor(Vec3::ZERO));
    }

    /// A colour pixel's ray in world coordinates, through its own calibration rather than the
    /// depth camera's. The optical ray has z = 1, so its trace distance is colour-camera depth.
    fn color_ray_dir(&self, cam: &ColorCamera, x: u32, y: u32) -> Vec3 {
        let k = cam.intrinsics;
        let (dx, dy) = cam.undistort((x as f32 - k.cx) / k.fx, (y as f32 - k.cy) / k.fy);
        let origin = cam.color_to_sensor(Vec3::ZERO);
        let direction = cam.color_to_sensor(Vec3::new(dx, dy, 1.0)) - origin;
        self.sensor_pose.rotation * direction
    }

    #[inline]
    fn ray_dir(&self, x: u32, y: u32) -> Vec3 {
        self.ray_dir_f(x as f32, y as f32, 0.0)
    }

    /// Ray through pixel (x, y) of a camera whose principal point is `cx_offset` px right of the
    /// depth camera's (the right IR camera).
    #[inline]
    fn ray_dir_f(&self, x: f32, y: f32, cx_offset: f32) -> Vec3 {
        let dx = (x - self.intrinsics.cx - cx_offset) / self.intrinsics.fx;
        let dz = -(y - self.intrinsics.cy) / self.intrinsics.fy;
        // Local ray (dx, 1, dz) guarantees t == depth along the optical axis (+Y).
        self.rot_mat * Vec3::new(dx, 1.0, dz)
    }

    /// The rectified IR pair: the left camera is the depth camera, the right one sits
    /// [`MOCK_BASELINE_MM`] along the sensor's +X.
    fn stereo_rig(&self) -> scancraft_core::StereoRig {
        scancraft_core::StereoRig {
            width: self.width,
            height: self.height,
            intrinsics: self.intrinsics,
            baseline_mm: MOCK_BASELINE_MM,
            disparity_offset_px: MOCK_RIGHT_CX_OFFSET,
            calibration_set: "mock".into(),
            rectification: None,
        }
    }
}

/// What the simulated scene looks like at one instant: how far the turntable (and everything on
/// it) has turned, and whether the static table around it is there.
#[derive(Clone, Copy, Debug)]
struct SceneState {
    /// Turntable angle about the world z axis, radians.
    angle: f32,
    static_table: bool,
    /// Marker stickers on the static table top too: the first this many of
    /// [`MOCK_TABLE_MARKERS`].
    table_markers: usize,
    platter_height_mm: f32,
    /// Only a rotationally symmetric vase (no flutes, no canister/block) with a material
    /// texture that turns with it: geometry cannot see its turn about the axis, colour can
    /// ([`MockMotion::smooth_textured_vase`]).
    smooth_textured_vase: bool,
    /// The vase's centre offset in the turntable frame ([`MockMotion::vase_offset_mm`]).
    vase_offset_mm: [f32; 2],
    /// [`MockMotion::vase_box_mm`].
    vase_box_mm: [f32; 2],
    /// Only the object carries a spin cue: no markers on the platter, no canister/block AO
    /// blotches ([`MockMotion::spin_cue_only_on_object`]).
    spin_cue_only_on_object: bool,
    /// The smooth vase's texture cell size, mm ([`MockMotion::texture_cell_mm`]).
    texture_cell_mm: f32,
    /// The smooth vase's dark-dot contrast ([`MockMotion::texture_contrast`]).
    texture_contrast: f32,
    /// Static clutter in the world frame ([`MockMotion::static_clutter`]).
    static_clutter: bool,
    /// The camera's yaw about the platter axis (where the clutter faces).
    view_yaw: f32,
    /// Deterministic depth noise amplitude, mm ([`MockMotion::depth_noise_mm`]).
    depth_noise_mm: f32,
    /// The print under the objects ([`MockMotion::paper`]).
    paper: u64,
    /// The veiling-glare washout profile ([`MockMotion::weak_texture`]).
    weak_texture: Option<WeakTexture>,
    /// The smooth vase's texture repeats every so many cells ([`MockMotion::texture_repeat_cells`]).
    texture_repeat_cells: u32,
    /// What stands in the smooth vase's place and how it is printed ([`MockMotion::part`]).
    part: MockPart,
    /// [`MockMotion::dark_platter`].
    dark_platter: bool,
    /// [`MockMotion::still_things`].
    still_things: &'static [StillThing],
}

impl Default for SceneState {
    fn default() -> Self {
        Self {
            angle: 0.0,
            static_table: false,
            table_markers: 0,
            platter_height_mm: 0.0,
            smooth_textured_vase: false,
            vase_offset_mm: [0.0, 0.0],
            vase_box_mm: [0.0, 0.0],
            spin_cue_only_on_object: false,
            texture_cell_mm: 7.0,
            texture_contrast: 1.0,
            static_clutter: false,
            view_yaw: 0.0,
            depth_noise_mm: 0.0,
            paper: 0,
            weak_texture: None,
            texture_repeat_cells: 0,
            part: MockPart::default(),
            dark_platter: false,
            still_things: &[],
        }
    }
}

impl SceneState {
    /// The smooth vase's effective dot contrast ([`MockMotion::texture_contrast`]), scaled down
    /// inside a weak-texture window ([`MockMotion::weak_texture`], scene SC2W): while the turn
    /// angle is inside a profile window the visible texture gives only a few colour matches.
    /// No profile, or outside the window: the plain contrast, bit-identical.
    fn vase_texture_contrast(&self) -> f32 {
        match self.weak_texture {
            Some(w) if w.period_deg > 0.0 && (self.angle.to_degrees() - w.start_deg).rem_euclid(w.period_deg) < w.width_deg => {
                self.texture_contrast * w.contrast
            }
            _ => self.texture_contrast,
        }
    }

    /// Whether the scanner gets no depth from this hit: the black platter, but for the white of its
    /// stickers.
    fn no_depth(&self, h: &RayHit) -> bool {
        self.dark_platter && h.material == SceneMaterial::Turntable && sticker_at(h, self) != 1
    }

    /// A world vector in the turntable's frame.
    #[inline]
    fn to_turntable(&self, v: Vec3) -> Vec3 {
        if self.angle == 0.0 {
            return v;
        }
        let (s, c) = (-self.angle).sin_cos();
        Vec3::new(c * v.x - s * v.y, s * v.x + c * v.y, v.z)
    }

    #[inline]
    fn to_world(&self, v: Vec3) -> Vec3 {
        if self.angle == 0.0 {
            return v;
        }
        let (s, c) = self.angle.sin_cos();
        Vec3::new(c * v.x - s * v.y, s * v.x + c * v.y, v.z)
    }
}

/// Marker stickers on the turntable top (z = 0, turntable frame): white 6 mm dots in a 1.5 mm
/// black ring, in an irregular pattern on the free rim of the disc, so they turn with the objects.
pub const MOCK_MARKERS: [[f32; 2]; 16] = [
    [97.0, 0.0],
    [91.0, 28.0],
    [88.0, 52.0],
    [72.0, 71.0],
    [40.0, 92.0],
    [6.0, 98.0],
    [-31.0, 90.0],
    [-58.0, 80.0],
    [-95.0, 26.0],
    [-100.0, -20.0],
    [-78.0, -60.0],
    [-30.0, -80.0],
    [-2.0, -97.0],
    [33.0, -91.0],
    [64.0, -70.0],
    [96.0, -36.0],
];
const MARKER_DOT_MM: f32 = 3.0;
const MARKER_RING_MM: f32 = 4.5;

/// Marker stickers on the static table around the turntable (world frame, on the table top at
/// z = -8 mm by default), placed only with [`MockMotion::table_markers`] (the first that many): beside and
/// behind the turntable, where the fixed turntable view sees the table (the near side is cut off
/// by the image's lower edge). They do not turn with the object: a second rigid marker set in
/// view. The first 13 are a sparse ring ([`MOCK_TABLE_MARKERS_SPARSE`], about 4-6 in view, fewer
/// than the turntable's 8-12), all 26 a dense one (more in view than on the turntable).
pub const MOCK_TABLE_MARKERS_SPARSE: usize = 13;
pub const MOCK_TABLE_MARKERS: [[f32; 2]; 26] = [
    [-150.0, -60.0],
    [-128.0, -20.0],
    [-141.0, 35.0],
    [-121.0, 80.0],
    [-95.0, 130.0],
    [-40.0, 145.0],
    [10.0, 128.0],
    [55.0, 148.0],
    [100.0, 125.0],
    [131.0, 70.0],
    [146.0, 10.0],
    [122.0, -45.0],
    [151.0, -86.0],
    [-182.0, 95.0],
    [-150.0, 110.0],
    [-135.0, 150.0],
    [-68.0, 118.0],
    [-15.0, 150.0],
    [30.0, 112.0],
    [78.0, 140.0],
    [125.0, 150.0],
    [165.0, 110.0],
    [160.0, 40.0],
    [118.0, 15.0],
    [175.0, -40.0],
    [-170.0, 0.0],
];

/// Like [`marker_at`] for the first `n` of the static table's stickers (`p`: world frame, on the
/// table top).
fn table_marker_at(p: Vec3, n: usize) -> i8 {
    for m in MOCK_TABLE_MARKERS.iter().take(n) {
        let d2 = (p.x - m[0]).powi(2) + (p.y - m[1]).powi(2);
        if d2 <= MARKER_DOT_MM * MARKER_DOT_MM {
            return 1;
        }
        if d2 <= MARKER_RING_MM * MARKER_RING_MM {
            return -1;
        }
    }
    0
}

/// The sticker (1 dot, -1 ring, 0 none) at a hit, on the turntable or on a marked table.
fn sticker_at(h: &RayHit, scene: &SceneState) -> i8 {
    match h.material {
        // With the spin cue only on the object, the platter carries no stickers.
        SceneMaterial::Turntable if !scene.spin_cue_only_on_object => marker_at(h.pos),
        SceneMaterial::MarkedTable => table_marker_at(h.pos, scene.table_markers),
        _ => 0,
    }
}

/// 0 outside every sticker, 1 on a white dot, -1 on its black ring (`p`: turntable frame).
fn marker_at(p: Vec3) -> i8 {
    if p.z < -0.5 {
        return 0;
    }
    for m in MOCK_MARKERS {
        let d2 = (p.x - m[0]).powi(2) + (p.y - m[1]).powi(2);
        if d2 <= MARKER_DOT_MM * MARKER_DOT_MM {
            return 1;
        }
        if d2 <= MARKER_RING_MM * MARKER_RING_MM {
            return -1;
        }
    }
    0
}

#[inline]
fn vase_radius(z: f32, angle: f32, smooth: bool) -> f32 {
    let dz = z - 55.0;
    let contour = 32.0 + 9.0 * (dz * 0.055).cos() - (dz * 0.015).powi(2) * 8.0;
    let flutes = if smooth { 0.0 } else { 2.5 * (6.0 * angle).sin() };
    (contour + flutes).max(14.0)
}

#[inline]
fn vase_sdf_eval(p: Vec3, smooth: bool) -> f32 {
    let angle = p.y.atan2(p.x);
    let r = (p.x * p.x + p.y * p.y).sqrt();
    r - vase_radius(p.z, angle, smooth)
}

fn vase_normal(p: Vec3, smooth: bool) -> Vec3 {
    let eps = 0.25f32;
    let gx = vase_sdf_eval(p + Vec3::X * eps, smooth) - vase_sdf_eval(p - Vec3::X * eps, smooth);
    let gy = vase_sdf_eval(p + Vec3::Y * eps, smooth) - vase_sdf_eval(p - Vec3::Y * eps, smooth);
    let gz = vase_sdf_eval(p + Vec3::Z * eps, smooth) - vase_sdf_eval(p - Vec3::Z * eps, smooth);
    Vec3::new(gx, gy, gz).normalize_or_zero()
}

fn intersect_cylinder_finite(
    orig: Vec3,
    dir: Vec3,
    cx: f32,
    cy: f32,
    radius: f32,
    z_min: f32,
    z_max: f32,
    material: SceneMaterial,
) -> Option<RayHit> {
    let ox = orig.x - cx;
    let oy = orig.y - cy;
    let a = dir.x * dir.x + dir.y * dir.y;
    let mut best: Option<RayHit> = None;

    if a > 1e-8 {
        let b = 2.0 * (ox * dir.x + oy * dir.y);
        let c = ox * ox + oy * oy - radius * radius;
        let disc = b * b - 4.0 * a * c;
        if disc >= 0.0 {
            let sqrt_d = disc.sqrt();
            let inv = 0.5 / a;
            for t in [(-b - sqrt_d) * inv, (-b + sqrt_d) * inv] {
                if t > 1e-3 && best.is_none_or(|b_hit| t < b_hit.t) {
                    let pos = orig + dir * t;
                    if pos.z >= z_min && pos.z <= z_max {
                        let normal = Vec3::new((pos.x - cx) / radius, (pos.y - cy) / radius, 0.0);
                        best = Some(RayHit { t, pos, normal, material });
                    }
                }
            }
        }
    }

    // Top cap at z_max (and bottom cap if seen from underneath).
    if dir.z.abs() > 1e-6 {
        let r2 = radius * radius;
        for (cap_z, nz) in [(z_max, 1.0f32), (z_min, -1.0f32)] {
            let t = (cap_z - orig.z) / dir.z;
            if t > 1e-3 && best.is_none_or(|b_hit| t < b_hit.t) {
                let pos = orig + dir * t;
                let dx = pos.x - cx;
                let dy = pos.y - cy;
                if dx * dx + dy * dy <= r2 {
                    best = Some(RayHit { t, pos, normal: Vec3::new(0.0, 0.0, nz), material });
                }
            }
        }
    }

    best
}

fn intersect_vase(orig: Vec3, dir: Vec3, smooth: bool) -> Option<RayHit> {
    const MAX_R: f32 = 46.0;
    const Z_MAX: f32 = 115.0;

    let mut t_enter = 0.0f32;
    let mut t_exit = f32::INFINITY;

    // Intersect with bounding cylinder (x^2 + y^2 <= MAX_R^2).
    let a = dir.x * dir.x + dir.y * dir.y;
    if a > 1e-8 {
        let b = 2.0 * (orig.x * dir.x + orig.y * dir.y);
        let c = orig.x * orig.x + orig.y * orig.y - MAX_R * MAX_R;
        let disc = b * b - 4.0 * a * c;
        if disc < 0.0 {
            return None;
        }
        let sqrt_d = disc.sqrt();
        let inv = 0.5 / a;
        t_enter = t_enter.max((-b - sqrt_d) * inv);
        t_exit = t_exit.min((-b + sqrt_d) * inv);
    } else if orig.x * orig.x + orig.y * orig.y > MAX_R * MAX_R {
        return None;
    }

    // Intersect with z slab [0, Z_MAX].
    if dir.z.abs() > 1e-6 {
        let tz0 = (0.0 - orig.z) / dir.z;
        let tz1 = (Z_MAX - orig.z) / dir.z;
        t_enter = t_enter.max(tz0.min(tz1));
        t_exit = t_exit.min(tz0.max(tz1));
    } else if orig.z < 0.0 || orig.z > Z_MAX {
        return None;
    }

    if t_exit <= t_enter.max(1e-3) {
        return None;
    }
    t_enter = t_enter.max(1e-3);

    // Check top cap first if the ray enters at z = Z_MAX.
    if dir.z < -1e-6 {
        let t_top = (Z_MAX - orig.z) / dir.z;
        if t_top >= t_enter - 1e-3 && t_top <= t_exit + 1e-3 {
            let p_top = orig + dir * t_top;
            if vase_sdf_eval(p_top, smooth) <= 0.0 {
                return Some(RayHit {
                    t: t_top,
                    pos: p_top,
                    normal: Vec3::Z,
                    material: SceneMaterial::Vase,
                });
            }
        }
    }

    const STEPS: usize = 16;
    let dt = (t_exit - t_enter) / STEPS as f32;
    let mut prev_t = t_enter;
    let mut prev_f = vase_sdf_eval(orig + dir * prev_t, smooth);
    if prev_f <= 0.0 {
        let pos = orig + dir * prev_t;
        return Some(RayHit { t: prev_t, pos, normal: vase_normal(pos, smooth), material: SceneMaterial::Vase });
    }

    for step in 1..=STEPS {
        let curr_t = t_enter + dt * step as f32;
        let curr_f = vase_sdf_eval(orig + dir * curr_t, smooth);
        if curr_f <= 0.0 {
            let (mut lo, mut hi) = (prev_t, curr_t);
            for _ in 0..5 {
                let mid = 0.5 * (lo + hi);
                if vase_sdf_eval(orig + dir * mid, smooth) <= 0.0 {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            let t = hi;
            let pos = orig + dir * t;
            return Some(RayHit {
                t,
                pos,
                normal: vase_normal(pos, smooth),
                material: SceneMaterial::Vase,
            });
        }
        prev_t = curr_t;
        prev_f = curr_f;
    }
    let _ = prev_f;
    None
}

/// The vase or, in the smooth scene, what [`MockMotion::part`] puts in its place.
fn intersect_part(orig: Vec3, dir: Vec3, scene: &SceneState) -> Option<RayHit> {
    let MockPart { shape, scale, .. } = scene.part;
    match shape {
        _ if !scene.smooth_textured_vase => intersect_vase(orig, dir, false),
        MockShape::Vase => intersect_vase(orig / scale, dir, true).map(|h| RayHit { t: h.t * scale, pos: h.pos * scale, ..h }),
        MockShape::Cylinder => intersect_cylinder_finite(orig, dir, 0.0, 0.0, 35.0 * scale, 0.0, 100.0 * scale, SceneMaterial::Vase),
        MockShape::Box => {
            let half = Vec3::new(35.0, 25.0, 45.0) * scale;
            intersect_obb(orig, dir, Vec3::new(0.0, 0.0, half.z), half, Vec3::X, Vec3::Y, SceneMaterial::Vase)
        }
        MockShape::Wedge { yaw_deg } => intersect_wedge(orig / scale, dir, yaw_deg as f32)
            .map(|h| RayHit { t: h.t * scale, pos: h.pos * scale, ..h }),
    }
}

/// [`MockShape::Wedge`]: half footprint, mm.
pub const MOCK_WEDGE_HALF_MM: [f32; 2] = [70.0, 50.0];
/// Its top: the height in the middle, mm, and the slope, degrees (lower towards the camera's side).
pub const MOCK_WEDGE_TOP_MM: f32 = 45.0;
pub const MOCK_WEDGE_SLOPE_DEG: f32 = 22.0;
/// The knob on the top: centre, radius and height over the top under its centre, mm.
const MOCK_WEDGE_KNOB: ([f32; 2], f32, f32) = ([8.0, 4.0], 14.0, 14.0);

/// The lugs at its sides: centre and half extents, mm.
const MOCK_WEDGE_LUGS: [([f32; 3], [f32; 3]); 3] = [
    ([80.0, 24.0, 14.0], [12.0, 14.0, 14.0]),
    ([-38.0, -56.0, 8.0], [10.0, 9.0, 8.0]),
    ([-20.0, 57.0, 24.0], [16.0, 8.0, 24.0]),
];

fn intersect_wedge(orig: Vec3, dir: Vec3, yaw_deg: f32) -> Option<RayHit> {
    let turn = Quat::from_rotation_z(yaw_deg.to_radians());
    let (o, d) = (turn.inverse() * orig, turn.inverse() * dir);
    let [a, b] = MOCK_WEDGE_HALF_MM;
    let (sin, cos) = MOCK_WEDGE_SLOPE_DEG.to_radians().sin_cos();
    // The convex block: inside where `n . p <= at` for every side.
    let sides = [
        (Vec3::X, a),
        (-Vec3::X, a),
        (Vec3::Y, b),
        (-Vec3::Y, b),
        (-Vec3::Z, 0.0),
        (Vec3::new(0.0, -sin, cos), MOCK_WEDGE_TOP_MM * cos),
    ];
    let (mut near, mut far, mut normal) = (1e-3f32, f32::INFINITY, Vec3::ZERO);
    let mut inside = true;
    for (n, at) in sides {
        let (slope, room) = (n.dot(d), at - n.dot(o));
        if slope.abs() < 1e-7 {
            inside &= room >= 0.0;
        } else if slope < 0.0 {
            if room / slope > near {
                (near, normal) = (room / slope, n);
            }
        } else {
            far = far.min(room / slope);
        }
    }
    let block = (inside && near <= far && normal != Vec3::ZERO)
        .then(|| RayHit { t: near, pos: o + d * near, normal, material: SceneMaterial::Vase });
    let ([kx, ky], radius, height) = MOCK_WEDGE_KNOB;
    let foot = MOCK_WEDGE_TOP_MM + ky * sin / cos;
    let knob = intersect_cylinder_finite(o, d, kx, ky, radius, foot - radius * sin / cos, foot + height, SceneMaterial::Vase);
    // Lugs of different sizes on three sides, so no two sides of the part look alike.
    let lugs = MOCK_WEDGE_LUGS.map(|(centre, half)| {
        intersect_obb(o, d, Vec3::from(centre), Vec3::from(half), Vec3::X, Vec3::Y, SceneMaterial::Vase)
    });
    let hit = [block, knob].into_iter().chain(lugs).flatten().min_by(|x, y| x.t.total_cmp(&y.t))?;
    Some(RayHit { pos: turn * hit.pos, normal: turn * hit.normal, ..hit })
}

fn intersect_block(orig: Vec3, dir: Vec3) -> Option<RayHit> {
    // Rotated box sitting on z = 0: center (-62, -14, 24), yaw 22 deg, half-extents (18, 15, 24).
    let center = Vec3::new(-62.0, -14.0, 24.0);
    let half = Vec3::new(18.0, 15.0, 24.0);
    let (s, c) = (-22.0f32.to_radians()).sin_cos();

    let rel = orig - center;
    let lo = Vec3::new(c * rel.x - s * rel.y, s * rel.x + c * rel.y, rel.z);
    let ld = Vec3::new(c * dir.x - s * dir.y, s * dir.x + c * dir.y, dir.z);

    let mut t_min = 1e-3f32;
    let mut t_max = f32::INFINITY;
    let mut hit_normal_local = Vec3::ZERO;

    let axes = [
        (lo.x, ld.x, half.x, Vec3::X),
        (lo.y, ld.y, half.y, Vec3::Y),
        (lo.z, ld.z, half.z, Vec3::Z),
    ];

    for (o, d, h, axis) in axes {
        if d.abs() < 1e-7 {
            if o.abs() > h {
                return None;
            }
        } else {
            let inv = 1.0 / d;
            let mut t1 = (-h - o) * inv;
            let mut t2 = (h - o) * inv;
            let mut n = -axis;
            if t1 > t2 {
                std::mem::swap(&mut t1, &mut t2);
                n = axis;
            }
            if t1 > t_min {
                t_min = t1;
                hit_normal_local = n;
            }
            t_max = t_max.min(t2);
            if t_min > t_max {
                return None;
            }
        }
    }

    if hit_normal_local == Vec3::ZERO {
        return None;
    }
    let (sw, cw) = (22.0f32.to_radians()).sin_cos();
    let normal = Vec3::new(
        cw * hit_normal_local.x - sw * hit_normal_local.y,
        sw * hit_normal_local.x + cw * hit_normal_local.y,
        hit_normal_local.z,
    );
    Some(RayHit {
        t: t_min,
        pos: orig + dir * t_min,
        normal,
        material: SceneMaterial::Block,
    })
}

/// An oriented box: `centre`, half extents `half` along the horizontal axes `u`, `v` and z.
fn intersect_obb(orig: Vec3, dir: Vec3, centre: Vec3, half: Vec3, u: Vec3, v: Vec3, material: SceneMaterial) -> Option<RayHit> {
    let rel = orig - centre;
    let lo = Vec3::new(rel.dot(u), rel.dot(v), rel.z);
    let ld = Vec3::new(dir.dot(u), dir.dot(v), dir.z);
    let mut t_min = 1e-3f32;
    let mut t_max = f32::INFINITY;
    let mut hit_normal = Vec3::ZERO;
    for (o, d, h, axis) in [(lo.x, ld.x, half.x, u), (lo.y, ld.y, half.y, v), (lo.z, ld.z, half.z, Vec3::Z)] {
        if d.abs() < 1e-7 {
            if o.abs() > h {
                return None;
            }
        } else {
            let inv = 1.0 / d;
            let mut t1 = (-h - o) * inv;
            let mut t2 = (h - o) * inv;
            let mut n = -axis;
            if t1 > t2 {
                std::mem::swap(&mut t1, &mut t2);
                n = axis;
            }
            if t1 > t_min {
                t_min = t1;
                hit_normal = n;
            }
            t_max = t_max.min(t2);
            if t_min > t_max {
                return None;
            }
        }
    }
    if hit_normal == Vec3::ZERO {
        return None;
    }
    Some(RayHit { t: t_min, pos: orig + dir * t_min, normal: hit_normal, material })
}

/// A static annular sector (a curved wall segment) in the world frame: radius `r_in..r_out`,
/// height `z_min..z_max`, centred on the atan2(y, x) angle `centre_ang` and covering
/// `+/- half_ang` around it. The camera is always outside `r_out`, so the entry face is among
/// the outer cylinder, the two z caps, the two end planes and (from inside the hole) the
/// inner cylinder; each candidate is checked against the other bounds and the nearest wins.
fn intersect_arc(orig: Vec3, dir: Vec3, r_in: f32, r_out: f32, z_min: f32, z_max: f32, centre_ang: f32, half_ang: f32, material: SceneMaterial) -> Option<RayHit> {
    let in_z = |p: Vec3| p.z >= z_min && p.z <= z_max;
    let in_r = |p: Vec3| {
        let r = p.x.hypot(p.y);
        r >= r_in && r <= r_out
    };
    let in_ang = |p: Vec3| {
        let mut d = p.y.atan2(p.x) - centre_ang;
        while d > std::f32::consts::PI {
            d -= std::f32::consts::TAU;
        }
        while d < -std::f32::consts::PI {
            d += std::f32::consts::TAU;
        }
        d.abs() <= half_ang
    };
    let mut best: Option<RayHit> = None;
    let mut consider = |t: f32, normal: Vec3, ok: bool| {
        if t > 1e-3 && ok && best.is_none_or(|b| t < b.t) {
            best = Some(RayHit { t, pos: orig + dir * t, normal, material });
        }
    };
    // Outer and inner cylinders.
    let a = dir.x * dir.x + dir.y * dir.y;
    if a > 1e-8 {
        let b = 2.0 * (orig.x * dir.x + orig.y * dir.y);
        for (r, entering) in [(r_out, true), (r_in, false)] {
            let c = orig.x * orig.x + orig.y * orig.y - r * r;
            let disc = b * b - 4.0 * a * c;
            if disc < 0.0 {
                continue;
            }
            let sqrt_d = disc.sqrt();
            // Entering the outer cylinder at the near root; entering the solid through the
            // inner wall (only reachable from inside the hole) at the far root.
            let t = if entering { (-b - sqrt_d) / (2.0 * a) } else { (-b + sqrt_d) / (2.0 * a) };
            let pos = orig + dir * t;
            let radial = Vec3::new(pos.x, pos.y, 0.0) / r;
            let normal = if entering { radial } else { -radial };
            consider(t, normal, in_z(pos) && in_ang(pos));
        }
    }
    // Top and bottom caps.
    if dir.z.abs() > 1e-6 {
        for (z, nz) in [(z_max, 1.0f32), (z_min, -1.0f32)] {
            let t = (z - orig.z) / dir.z;
            let pos = orig + dir * t;
            consider(t, Vec3::new(0.0, 0.0, nz), in_r(pos) && in_ang(pos));
        }
    }
    // The two end planes (through the z axis).
    for (end_ang, sign) in [(centre_ang + half_ang, 1.0f32), (centre_ang - half_ang, -1.0f32)] {
        let n = Vec3::new(-end_ang.sin(), end_ang.cos(), 0.0) * sign;
        let denom = n.dot(dir);
        if denom.abs() < 1e-7 {
            continue;
        }
        let t = -n.dot(orig) / denom;
        let pos = orig + dir * t;
        consider(t, n, in_r(pos) && in_z(pos) && in_ang(pos));
    }
    best
}

/// Nearest hit of a world ray. The turntable and the objects on it are traced in the turntable's
/// frame (turned by `scene.angle`); the static table in the world.
/// Deterministic Gaussian depth noise (Box-Muller from a hash of pixel and frame index),
/// scaled by `scene.depth_noise_mm`. Exactly 0.0 when the amplitude is 0, so the default
/// depth stays bit-identical.
fn depth_noise(scene: &SceneState, x: u32, y: u32, frame_index: u64) -> f32 {
    if scene.depth_noise_mm == 0.0 {
        return 0.0;
    }
    let mut h = (x as u64).wrapping_mul(0x9E37_79B9)
        ^ (y as u64).wrapping_mul(0x85EB_CA6B)
        ^ frame_index.wrapping_mul(0xC2B2_AE35);
    h ^= h >> 13;
    h = h.wrapping_mul(0x5BD1_E995);
    h ^= h >> 15;
    let u1 = ((h % 1_000_000) as f32 + 0.5) / 1_000_000.0;
    let u2 = (((h / 1_000_000) % 1_000_000) as f32 + 0.5) / 1_000_000.0;
    let gauss = (-2.0f32 * u1.ln()).sqrt() * (std::f32::consts::TAU * u2).cos();
    gauss * scene.depth_noise_mm
}

fn trace_scene_at(orig: Vec3, dir: Vec3, scene: &SceneState) -> Option<RayHit> {
    let (o, d) = (scene.to_turntable(orig), scene.to_turntable(dir));
    let mut best: Option<RayHit> = None;
    let vase_offset = Vec3::new(scene.vase_offset_mm[0], scene.vase_offset_mm[1], 0.0);
    let candidates = [
        intersect_cylinder_finite(o, d, 0.0, 0.0, 105.0, -8.0, 0.0, SceneMaterial::Turntable),
        // The vase stands at its offset: trace it in a frame shifted by the offset and put
        // the hit position back into the turntable frame (texture and AO look up the offset
        // axis themselves).
        if scene.vase_box_mm[0] > 0.0 {
            let [half, height] = scene.vase_box_mm;
            let centre = vase_offset + Vec3::Z * (0.5 * height);
            intersect_obb(o, d, centre, Vec3::new(half, half, 0.5 * height), Vec3::X, Vec3::Y, SceneMaterial::Vase)
        } else {
            intersect_part(o - vase_offset, d, scene).map(|h| RayHit { pos: h.pos + vase_offset, ..h })
        },
        // The smooth scene has the vase alone: the canister and block would give geometry
        // their absolute angle as they turn.
        if scene.smooth_textured_vase { None } else { intersect_cylinder_finite(o, d, 66.0, 14.0, 21.0, 0.0, 76.0, SceneMaterial::Canister) },
        if scene.smooth_textured_vase { None } else { intersect_block(o, d) },
    ];
    for hit in candidates.into_iter().flatten() {
        if best.is_none_or(|b| hit.t < b.t) {
            best = Some(hit);
        }
    }
    // (The ray parameter is the same in both frames: the rotation keeps lengths.)
    let mut best = best.map(|h| RayHit { normal: scene.to_world(h.normal), ..h });
    if scene.static_table && dir.z < -1e-6 {
        let t = (-scene.platter_height_mm - orig.z) / dir.z;
        let pos = orig + dir * t;
        if t > 1e-3 && pos.x.abs() < 400.0 && pos.y.abs() < 400.0 && best.is_none_or(|b| t < b.t) {
            let material = if scene.table_markers > 0 { SceneMaterial::MarkedTable } else { SceneMaterial::Table };
            best = Some(RayHit { t, pos, normal: Vec3::Z, material });
        }
    }
    // A static wall behind the turntable (in range of the depth window above the objects).
    if scene.static_table && dir.y > 1e-6 {
        let t = (STATIC_WALL_Y - orig.y) / dir.y;
        let pos = orig + dir * t;
        if t > 1e-3 && pos.x.abs() < 400.0 && (-scene.platter_height_mm..400.0).contains(&pos.z) && best.is_none_or(|b| t < b.t) {
            best = Some(RayHit { t, pos, normal: -Vec3::Y, material: SceneMaterial::Table });
        }
    }
    // Static clutter in the world frame, never turned with the turntable
    // ([`MockMotion::static_clutter`]): a box and a rim arc on the camera's base azimuth (the
    // rig's yaw without `sway`; `SceneState::view_yaw` carries that base, not the per-frame
    // swayed yaw, so the clutter stays world-fixed — review finding F8) — the near side, the
    // static near-layer structure a live NoSupport pass sees in front of the object.
    if scene.static_clutter {
        // The camera's azimuth: at rig yaw 0 the camera sits at -Y, so the direction from the
        // platter axis to the camera is (sin yaw, -cos yaw).
        let look = Vec3::new(scene.view_yaw.sin(), -scene.view_yaw.cos(), 0.0);
        let side = Vec3::new(look.y, -look.x, 0.0);
        // (i) A box 150 (tangential) x 40 (radial) x 30 mm at 130 mm radius, z -8..+22 mm
        // relative to the platter top (world z 0).
        let centre = look * 130.0 + Vec3::new(0.0, 0.0, 7.0);
        if let Some(h) = intersect_obb(orig, dir, centre, Vec3::new(20.0, 75.0, 15.0), look, side, SceneMaterial::Clutter) {
            if best.is_none_or(|b| h.t < b.t) {
                best = Some(h);
            }
        }
        // (ii) A static rim arc: annulus r 105-113 mm, z -10..+2, the 140 deg facing the camera.
        let centre_ang = look.y.atan2(look.x);
        if let Some(h) = intersect_arc(orig, dir, 105.0, 113.0, -10.0, 2.0, centre_ang, 70.0f32.to_radians(), SceneMaterial::Clutter) {
            if best.is_none_or(|b| h.t < b.t) {
                best = Some(h);
            }
        }
    }
    for thing in scene.still_things {
        if let Some(h) = thing.intersect(orig, dir).filter(|h| best.is_none_or(|b| h.t < b.t)) {
            best = Some(h);
        }
    }
    best
}

/// A thing beside or behind the turntable that never turns ([`MockMotion::still_things`]). World
/// frame, mm: the platter's axis is z and its top z = 0, the scanner looks along +y.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum StillThing {
    /// A box, turned by `yaw_deg` about z.
    Block { centre: [f32; 3], half: [f32; 3], yaw_deg: f32 },
    /// A round upright post.
    Post { at: [f32; 2], radius: f32, z: [f32; 2] },
}

impl StillThing {
    fn intersect(&self, orig: Vec3, dir: Vec3) -> Option<RayHit> {
        match *self {
            StillThing::Block { centre, half, yaw_deg } => {
                let (s, c) = yaw_deg.to_radians().sin_cos();
                intersect_obb(orig, dir, centre.into(), half.into(), Vec3::new(c, s, 0.0), Vec3::new(-s, c, 0.0), SceneMaterial::Clutter)
            }
            StillThing::Post { at, radius, z } => intersect_cylinder_finite(orig, dir, at[0], at[1], radius, z[0], z[1], SceneMaterial::Clutter),
        }
    }
}

/// Things of several shapes around the turntable, none nearer to its axis than 120 mm (the platter
/// has 105): a board and a bar behind it, a post, a box on the left, a low ledge on the right.
pub const MOCK_STILL_THINGS: &[StillThing] = &[
    StillThing::Block { centre: [-60.0, 190.0, 60.0], half: [40.0, 5.0, 45.0], yaw_deg: 12.0 },
    StillThing::Block { centre: [80.0, 185.0, 112.0], half: [45.0, 5.0, 6.0], yaw_deg: 0.0 },
    StillThing::Post { at: [92.0, 118.0], radius: 9.0, z: [-8.0, 70.0] },
    StillThing::Block { centre: [-172.0, 45.0, 12.0], half: [18.0, 25.0, 18.0], yaw_deg: 0.0 },
    StillThing::Block { centre: [155.0, -10.0, -2.0], half: [25.0, 30.0, 6.0], yaw_deg: -8.0 },
];

/// The scanner as it stood in the recordings the option copies: it looks at the platter at a flat angle.
pub const DARK_PLATTER_ELEVATION_DEG: f32 = 18.0;

/// The static wall of the turntable scene: the plane y = 160 mm (world) behind the turntable.
const STATIC_WALL_Y: f32 = 160.0;

/// The factor a printed table (or wall) darkens its colour by ([`MockPart::desk_print`]): 9 mm cells of
/// different grey, none like its neighbour. 1 without a print.
fn desk_print(h: &RayHit, contrast: f32) -> f32 {
    if contrast == 0.0 {
        return 1.0;
    }
    let (a, b) = if h.normal.z > 0.5 { (h.pos.x, h.pos.y) } else { (h.pos.x + 3000.0, h.pos.z) };
    let mut hash = ((a / 9.0).floor() as i64 as u64).wrapping_mul(0x9E37_79B9) ^ ((b / 9.0).floor() as i64 as u64).wrapping_mul(0x85EB_CA6B);
    hash ^= hash >> 13;
    hash = hash.wrapping_mul(0x5BD1_E995);
    hash ^= hash >> 15;
    1.0 - contrast * (hash % 128) as f32 / 127.0
}

fn shade_rgb(hit: Option<RayHit>, y: u32, height: u32, scene: &SceneState) -> [u8; 3] {
    let Some(h) = hit else {
        // Cool grey-blue studio backdrop gradient (B > R).
        let t = y as f32 / height.max(1) as f32;
        return [
            (28.0 + t * 10.0) as u8,
            (35.0 + t * 19.0) as u8,
            (49.0 + t * 25.0) as u8,
        ];
    };

    let n = h.normal.normalize_or_zero();
    let key_dir = Vec3::new(0.42, -0.68, 0.60).normalize();
    let fill_dir = Vec3::new(-0.55, -0.35, 0.40).normalize();
    let key = n.dot(key_dir).max(0.0);
    let fill = n.dot(fill_dir).max(0.0);
    let mut light = 0.28 + 0.62 * key + 0.18 * fill;

    let base = match h.material {
        SceneMaterial::Turntable => {
            let r = (h.pos.x * h.pos.x + h.pos.y * h.pos.y).sqrt();
            let ring = if (r % 24.0) < 1.2 { 0.86 } else { 1.0 };
            // Soft ambient occlusion halo around objects resting on the turntable. The vase's
            // halo follows its offset axis (`x - 0.0 == x` bitwise, so a zero offset is
            // identical to the original centred vase).
            let (dx, dy) = (h.pos.x - scene.vase_offset_mm[0], h.pos.y - scene.vase_offset_mm[1]);
            let d_vase = ((dx * dx + dy * dy).sqrt() - 38.0).clamp(0.0, 14.0) / 14.0;
            let ao = if scene.spin_cue_only_on_object {
                // No canister/block blotches: they would be a spin cue on the platter.
                0.55 + 0.45 * d_vase
            } else {
                let d_can = ((Vec3::new(h.pos.x - 66.0, h.pos.y - 14.0, 0.0).length()) - 21.0).clamp(0.0, 10.0) / 10.0;
                let d_blk = ((Vec3::new(h.pos.x + 62.0, h.pos.y + 14.0, 0.0).length()) - 18.0).clamp(0.0, 10.0) / 10.0;
                0.55 + 0.45 * d_vase.min(d_can).min(d_blk)
            };
            light *= ao * ring;
            if scene.dark_platter {
                Vec3::splat(12.0)
            } else if h.pos.z < -0.5 {
                Vec3::new(110.0, 115.0, 124.0)
            } else if scene.paper != 0 {
                Vec3::splat(230.0 * paper_at(scene.paper, h.pos))
            } else {
                Vec3::new(168.0, 173.0, 180.0)
            }
        }
        SceneMaterial::Vase => {
            let glaze = (h.pos.z * 0.14).sin() * 0.5 + 0.5;
            let mut base = Vec3::new(196.0 + 28.0 * glaze, 92.0 + 24.0 * (1.0 - glaze), 60.0 + 16.0 * glaze);
            if scene.smooth_textured_vase {
                // Material texture about the vase's own (offset) axis: dark speckle dots on a
                // `texture_cell_mm` (arc × height) grid, centres jittered per cell by hash,
                // dot factor scaled by `texture_contrast`. The dots turn with the part — they
                // are what colour features can track the turn by when the surface itself is
                // rotationally symmetric.
                let angle = (h.pos.y - scene.vase_offset_mm[1]).atan2(h.pos.x - scene.vase_offset_mm[0]);
                let cell = scene.texture_cell_mm;
                let part = scene.part;
                let (mut u, mut up) = (angle * 38.0 * part.scale, h.pos.z);
                if matches!(part.shape, MockShape::Box | MockShape::Wedge { .. }) {
                    // Around the box face by face, the lid beside them.
                    let n = scene.to_turntable(h.normal);
                    (u, up) = match n {
                        n if n.z > 0.5 => (h.pos.x + 2000.0, h.pos.y),
                        n if n.x.abs() > 0.5 => (h.pos.y + 500.0 * n.x.signum(), h.pos.z),
                        n => (h.pos.x + 1000.0 * n.y.signum(), h.pos.z),
                    };
                }
                let cell_u = (u / cell).floor() as i64;
                let cell_z = (up / cell).floor() as i64;
                // A repeating print has the same dots every few cells, in both directions.
                let repeat = scene.texture_repeat_cells as i64;
                let (id_u, id_z) = match repeat {
                    0 => (cell_u, cell_z),
                    _ if part.repeats_around_only => (cell_u.rem_euclid(repeat), cell_z),
                    _ => (cell_u.rem_euclid(repeat), cell_z.rem_euclid(repeat)),
                };
                let mut hash = (id_u as u64).wrapping_mul(0x9E37_79B9) ^ (id_z as u64).wrapping_mul(0x85EB_CA6B);
                hash ^= hash >> 13;
                hash = hash.wrapping_mul(0xC2B2_AE35);
                hash ^= hash >> 16;
                let printed = part.printed_deg >= 360.0 || angle.to_degrees().rem_euclid(360.0) < part.printed_deg;
                if printed && (hash % 4 != 0 || repeat > 0) {
                    let cu = cell_u as f32 * cell + ((hash % 1000) as f32 / 1000.0) * cell;
                    let cz = cell_z as f32 * cell + (((hash / 1000) % 1000) as f32 / 1000.0) * cell;
                    if (u - cu).powi(2) + (up - cz).powi(2) < 2.4f32.powi(2) {
                        // 0.22 at contrast 1.0 (bit-identical to the original factor), scaled
                        // toward 1.0 (invisible dots) as the contrast drops. The weak-texture
                        // window (scene SC2W) scales the contrast down while the turn angle is
                        // inside it.
                        base *= 0.22 + (1.0 - 0.22) * (1.0 - scene.vase_texture_contrast());
                    }
                }
            }
            base
        }
        SceneMaterial::Canister => {
            if n.z > 0.8 {
                Vec3::new(82.0, 144.0, 228.0)
            } else {
                Vec3::new(46.0, 106.0, 214.0)
            }
        }
        SceneMaterial::Block => Vec3::new(68.0, 174.0, 98.0),
        SceneMaterial::Clutter => {
            // Non-periodic grey texture: hash-based 6 mm cells of the world position, so
            // colour features can lock onto the static structure.
            let cell = 6.0f32;
            let cx = (h.pos.x / cell).floor() as i64;
            let cy = (h.pos.y / cell).floor() as i64;
            let cz = (h.pos.z / cell).floor() as i64;
            let mut hash = (cx as u64).wrapping_mul(0x9E37_79B9) ^ (cy as u64).wrapping_mul(0x85EB_CA6B) ^ (cz as u64).wrapping_mul(0xC2B2_AE35);
            hash ^= hash >> 13;
            hash = hash.wrapping_mul(0x5BD1_E995);
            hash ^= hash >> 15;
            Vec3::splat(96.0 + (hash % 128) as f32)
        }
        SceneMaterial::Table | SceneMaterial::MarkedTable => {
            let grain = ((h.pos.x * 0.07).sin() * (h.pos.y * 0.05).cos()) * 0.06 + 1.0;
            Vec3::new(120.0, 96.0, 74.0) * grain * desk_print(&h, scene.part.desk_print)
        }
    };
    let base = match sticker_at(&h, scene) {
        1 => Vec3::splat(235.0),
        -1 => Vec3::splat(14.0),
        _ => base,
    };

    let c = base * light;
    [
        c.x.clamp(0.0, 255.0) as u8,
        c.y.clamp(0.0, 255.0) as u8,
        c.z.clamp(0.0, 255.0) as u8,
    ]
}

/// How bright print `paper` is at `p` (0.2-1): blots of 4 mm, no two spots alike.
fn paper_at(paper: u64, p: Vec3) -> f32 {
    let cell = |v: f32| (v / 4.0).floor() as i64 as u64;
    let hash = cell(p.x).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ cell(p.y).wrapping_mul(0xC2B2_AE3D_27D4_EB4F) ^ paper;
    let hash = (hash ^ (hash >> 31)).wrapping_mul(0x94D0_49BB_1331_11EB);
    0.2 + 0.8 * (hash >> 56) as f32 / 255.0
}

/// Infrared brightness of the black platter ([`MockMotion::dark_platter`]).
const DARK_ALBEDO: f32 = 2.0;

fn shade_ir(hit: Option<RayHit>, scene: &SceneState) -> u8 {
    let Some(h) = hit else {
        return 16;
    };
    let n = h.normal.normalize_or_zero();
    let key = n.dot(Vec3::new(0.30, -0.78, 0.55).normalize()).max(0.0);
    match sticker_at(&h, scene) {
        // Retro-reflective dot (bright whatever the light) in a black ring.
        1 => return 250,
        -1 => return 12,
        _ => {}
    }
    let albedo = match h.material {
        SceneMaterial::Turntable if scene.dark_platter => DARK_ALBEDO,
        SceneMaterial::Turntable if scene.paper != 0 && h.pos.z > -0.5 => 200.0 * paper_at(scene.paper, h.pos),
        SceneMaterial::Turntable => 145.0,
        SceneMaterial::Vase => 195.0,
        SceneMaterial::Canister => 165.0,
        SceneMaterial::Block => 175.0,
        SceneMaterial::Clutter => 130.0,
        SceneMaterial::Table | SceneMaterial::MarkedTable => 120.0,
    };
    (albedo * (0.30 + 0.70 * key)).clamp(24.0, 255.0) as u8
}

/// IR grey level of pixel (x, y), with marker stickers anti-aliased (3 x 3 samples) so their
/// centres are found with sub-pixel accuracy.
fn ir_pixel(rig: &CameraRig, origin: Vec3, x: u32, y: u32, cx_offset: f32, scene: &SceneState, hit: Option<RayHit>) -> u8 {
    let near = |list: &[[f32; 2]], p: Vec3| list.iter().any(|m| (p.x - m[0]).powi(2) + (p.y - m[1]).powi(2) < (MARKER_RING_MM + 2.0).powi(2));
    let near_marker = hit.is_some_and(|h| match h.material {
        SceneMaterial::Turntable if !scene.spin_cue_only_on_object => h.pos.z > -0.5 && near(&MOCK_MARKERS, h.pos),
        SceneMaterial::MarkedTable => near(&MOCK_TABLE_MARKERS[..scene.table_markers.min(MOCK_TABLE_MARKERS.len())], h.pos),
        _ => false,
    });
    if !near_marker {
        return shade_ir(hit, scene);
    }
    let mut sum = 0u32;
    for sy in [-1.0f32 / 3.0, 0.0, 1.0 / 3.0] {
        for sx in [-1.0f32 / 3.0, 0.0, 1.0 / 3.0] {
            let dir = rig.ray_dir_f(x as f32 + sx, y as f32 + sy, cx_offset);
            sum += shade_ir(trace_scene_at(origin, dir, scene), scene) as u32;
        }
    }
    (sum / 9) as u8
}

/// The things the simulated scene is made of, as the truth of what is seen where
/// ([`MockDevice::scan_object_image`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum MockObject {
    Turntable = 1,
    Vase = 2,
    Canister = 3,
    Block = 4,
    /// The static table and wall of the turntable scene.
    Table = 5,
}

impl MockObject {
    fn of(material: SceneMaterial) -> Self {
        match material {
            SceneMaterial::Turntable => Self::Turntable,
            SceneMaterial::Vase => Self::Vase,
            SceneMaterial::Canister => Self::Canister,
            SceneMaterial::Block => Self::Block,
            // Static clutter counts as the static table for truth masks.
            SceneMaterial::Table | SceneMaterial::MarkedTable | SceneMaterial::Clutter => Self::Table,
        }
    }

    fn from_id(id: u8) -> Option<Self> {
        [Self::Turntable, Self::Vase, Self::Canister, Self::Block, Self::Table].into_iter().find(|o| *o as u8 == id)
    }
}

/// What the colour camera of one simulated frame sees at each pixel: the exact silhouette of every
/// object (a truth source for masks; nothing a real scanner delivers).
#[derive(Clone, Debug)]
pub struct ObjectImage {
    pub width: u32,
    pub height: u32,
    /// Row-major [`MockObject`] ids, 0 where the ray hits nothing.
    ids: Vec<u8>,
}

impl ObjectImage {
    /// The object seen at pixel (x, y).
    pub fn at(&self, x: u32, y: u32) -> Option<MockObject> {
        if x >= self.width || y >= self.height {
            return None;
        }
        MockObject::from_id(self.ids[(y * self.width + x) as usize])
    }

    /// 255 where `object` is seen, else 0 (row-major, `width * height`), optionally grown by
    /// `dilate_px` pixels (a square structuring element, as a mask with a loose edge).
    pub fn mask_of(&self, object: MockObject, dilate_px: u32) -> Vec<u8> {
        let (w, h) = (self.width as usize, self.height as usize);
        let mut m: Vec<u8> = self.ids.iter().map(|&id| if id == object as u8 { 255 } else { 0 }).collect();
        for _ in 0..dilate_px {
            // Separable one-pixel growth: rows, then columns.
            let src = m.clone();
            for y in 0..h {
                for x in 0..w {
                    let on = src[y * w + x] > 0 || (x > 0 && src[y * w + x - 1] > 0) || (x + 1 < w && src[y * w + x + 1] > 0);
                    m[y * w + x] = if on { 255 } else { 0 };
                }
            }
            let src = m.clone();
            for y in 0..h {
                for x in 0..w {
                    let on = src[y * w + x] > 0 || (y > 0 && src[(y - 1) * w + x] > 0) || (y + 1 < h && src[(y + 1) * w + x] > 0);
                    m[y * w + x] = if on { 255 } else { 0 };
                }
            }
        }
        m
    }
}

/// A weak-texture profile over the turntable angle ([`MockMotion::weak_texture`]): while the
/// platter's turn angle falls inside a window of the profile, the smooth vase's dot contrast is
/// scaled down, so the colour tracker finds only a handful of matches on it — the weak-texture
/// stretches of the live passes (stage S4 of the colour-geometry plan, scene SC2W). The profile
/// is indexed by the turn angle, i.e. by which stretch of the turn the pass is in, which gives
/// exact frame-level control of the weak stretches; a profile fixed on the vase's material
/// azimuth cannot produce 10-15-frame stretches at SC2's 0.25 deg a frame inside a
/// few-hundred-frame scene, because the camera sees ~140 deg of the vase's azimuth at once.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WeakTexture {
    /// The profile's period over the turntable angle, degrees.
    pub period_deg: f32,
    /// The weak window's width within each period, degrees.
    pub width_deg: f32,
    /// Turntable angle (degrees) at which the first window starts.
    pub start_deg: f32,
    /// The multiplier on the vase's texture contrast inside the window: 1.0 unchanged, 0.0 dots
    /// invisible.
    pub contrast: f32,
}

/// How the simulated scene moves from one frame to the next.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MockMotion {
    /// Handheld: the camera orbits the static desk scene by this much per frame, radians.
    pub orbit_step_rad: f32,
    /// Turntable: the camera is fixed and the turntable (with everything on it) turns by this much
    /// per frame, radians.
    pub turntable_step_rad: f32,
    /// Time between frames, ms.
    pub period_ms: u64,
    /// Tests: uneven device times, as the POP 4 sends them (frames in pairs, +56 ms and
    /// +255 ms apart): the gap before frame `i` (from 2 on) alternates between the two
    /// values, even `i` the first, odd `i` the second; frame 1 is stamped with the first.
    /// `None` (default): every frame `period_ms` after the previous one. The pacing of the
    /// stream stays `period_ms`; only the stamps the frames carry are uneven.
    pub uneven_period_ms: Option<(u64, u64)>,
    /// Tests: in these frames (inclusive) the scanner is knocked 90 mm sideways, which the IMU
    /// does not see: the tracker must refuse those frames. It returns to its normal path after
    /// them (the scene is still the same, so it can lock onto it again).
    pub disturb_frames: Option<(u64, u64)>,
    /// Tests: every n-th frame's colour frame arrives after its depth frame, so the frame is
    /// delivered without colour while the colour frame is still recorded (as a real scanner's
    /// colour stream does when it lags). A recording alone cannot tell which frames those were.
    pub late_color_every: Option<u64>,
    /// Tests, handheld passes: in these frames (inclusive) the object is turned by hand
    /// (`turntable_step_rad` a frame, the scanner stands still), in every other frame the scanner
    /// orbits as usual. The scene has the static table and wall of the turntable scenes, so there
    /// is a background that does not move with the object.
    pub hand_turn: Option<(u64, u64)>,
    /// Turntable scenes (turntable passes, and handheld passes with `hand_turn`): marker stickers
    /// on the static table too, the first this many of [`MOCK_TABLE_MARKERS`] (13: a sparse ring,
    /// 26: a dense one), a second rigid marker set that does not turn with the object. 0 (none)
    /// by default.
    pub table_markers: usize,
    /// Distance from the static table to the platter top.
    pub platter_height_mm: f32,
    /// Turntable passes turned in steps (`TurntableMode::TurntableStep` used as meant): the
    /// turntable stands still and every this many frames jumps by that many
    /// `turntable_step_rad` at once. 0 or 1: it turns a little every frame (default).
    pub turn_every: u64,
    /// Turntable passes: the scanner is held instead of standing on a tripod and sways while the
    /// turntable turns ([`MockSway`]). `None`: the scanner stands still (default).
    pub sway: Option<MockSway>,
    /// Tests: the turntable scene is a single rotationally symmetric vase (no flutes, no
    /// other objects) carrying a material texture that turns with it, so only colour
    /// features can see its turn. Default false (the usual three-object scene).
    pub smooth_textured_vase: bool,
    /// The vase's centre offset in the turntable frame, mm (default [0, 0]: centred on the
    /// platter axis). The vase's texture and its AO halo on the platter follow the offset.
    pub vase_offset_mm: [f32; 2],
    /// An upright square box in the vase's place, `[half side, height]` mm, with the vase's
    /// colours and texture: its shape holds a picture, but looks the same turned by 90 degrees.
    /// `[0, 0]` (default): the vase.
    pub vase_box_mm: [f32; 2],
    /// Only the object carries a spin cue: no marker stickers on the platter and no
    /// canister/block AO blotches on it (default false). With a smooth vase this makes the
    /// object's own texture the only thing that turns visibly.
    pub spin_cue_only_on_object: bool,
    /// The smooth vase's texture cell size, mm (default 7.0, the original cell).
    pub texture_cell_mm: f32,
    /// The smooth vase's dark-dot contrast: 1.0 keeps the original dot factor 0.22, lower
    /// values scale it toward 1.0 (invisible dots) (default 1.0).
    pub texture_contrast: f32,
    /// Static clutter in the world (table) frame that never turns with the turntable
    /// (default false): a box at 130 mm radius on the camera azimuth and a static rim arc
    /// at the platter's rim, both with a hash-based grey texture. Reproduces the static
    /// near-layer structure of a NoSupport turntable pass.
    pub static_clutter: bool,
    /// How the turn rate varies over the pass (default [`TurnProfile::Constant`], which
    /// with `turn_every` reproduces the original cumulative angle bit for bit).
    pub turn_profile: TurnProfile,
    /// Deterministic Gaussian depth noise amplitude, mm, hashed from (pixel, frame index)
    /// (default 0.0: no noise, bit-identical depth).
    pub depth_noise_mm: f32,
    /// The camera's distance from its look-at target, mm (default `None`: the original
    /// distances — 330 turntable, 280 handheld orbit). A closer camera frames the object
    /// larger, as an operator framing a part does; the colour-geometry scenes use it because
    /// at the default distance the object is a small part of the whole frame a NoSupport pass
    /// registers, and the static platter and desk then outvote it in both colour and ICP.
    pub camera_distance_mm: Option<f32>,
    /// Turntable passes without [`sway`](Self::sway): how steeply the scanner looks down at the
    /// platter, degrees (default `None`: 30, or [`DARK_PLATTER_ELEVATION_DEG`] with a black one).
    pub camera_elevation_deg: Option<f32>,
    /// Handheld passes: the objects stand on printed paper (seen by the colour and the IR cameras);
    /// every value is another print. 0 (default): a plain base.
    pub paper: u64,
    /// Hybrid HD: the stripe images show the scene this many ms before the dot pair (the real
    /// scanner: about 30 ms, `docs/reports/2026-12-27-hybrid-time-gap.md`). 0 (default): dots and
    /// stripes show the same instant.
    pub hybrid_fringe_gap_ms: u64,
    /// Turntable passes: the platter is black and gives no depth, only the white of its stickers does,
    /// and there is no table or wall ([`still_things`](Self::still_things) says what stands around it).
    /// The scanner looks at it from [`DARK_PLATTER_ELEVATION_DEG`]. Default false: a light platter on
    /// a light table.
    pub dark_platter: bool,
    /// Turntable passes: what stands beside and behind the turntable and does not turn
    /// ([`MOCK_STILL_THINGS`]). Default: nothing.
    pub still_things: &'static [StillThing],
    /// Another run of the noise of the same scene (depth and Hybrid HD pictures). Default 0.
    pub noise_seed: u64,
    /// Tests: stretches of frames whose visible texture gives only a few colour matches
    /// ([`WeakTexture`]): the smooth vase's dot contrast scaled down while the turntable angle
    /// is inside a profile window. `None` (default): no profile, bit-identical rendering.
    pub weak_texture: Option<WeakTexture>,
    /// Tests: the smooth vase carries a repeating print: its dots are the same every so many
    /// texture cells, around and up. 0 (default): no two cells are alike.
    pub texture_repeat_cells: u32,
    /// Tests: what stands in the smooth vase's place, how it is printed and whether the desk is.
    pub part: MockPart,
}

/// The part of the smooth single-object scene ([`MockMotion::smooth_textured_vase`]) and the prints in it.
/// The default is the vase, printed all around, on a plain desk.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MockPart {
    pub shape: MockShape,
    /// Its size: 1 is 70 mm across and about 100 mm high.
    pub scale: f32,
    /// The part's own print covers this much of its way around, degrees; the rest is plain.
    pub printed_deg: f32,
    /// [`MockMotion::texture_repeat_cells`] repeats the print around the part only, not up it.
    pub repeats_around_only: bool,
    /// The static desk and wall are printed too, with this contrast (0: plain).
    pub desk_print: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MockShape {
    Vase,
    Cylinder,
    Box,
    /// A wide block ([`MOCK_WEDGE_HALF_MM`]) with a sloped flat top and a knob on it, turned by
    /// `yaw_deg` about the platter axis. At 0 the top faces the camera at the start of a
    /// turntable pass.
    Wedge { yaw_deg: i16 },
}

impl Default for MockPart {
    fn default() -> Self {
        Self { shape: MockShape::Vase, scale: 1.0, printed_deg: 360.0, repeats_around_only: false, desk_print: 0.0 }
    }
}

/// How the simulated turntable's turn rate varies from frame to frame
/// ([`MockMotion::turn_profile`]). `rate(i)` is the rate of the step from frame `i + 1` to
/// frame `i + 2` (0-based steps), in units of [`MockMotion::turntable_step_rad`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TurnProfile {
    /// The plain step every frame; `turn_every > 1` keeps its meaning: the turntable stands
    /// still and jumps `turn_every` steps every `turn_every` frames.
    Constant,
    /// `rate(i) = 1 + amp * sin(2 pi i / period_frames)`: an uneven hand on the platter.
    Uneven { amp: f32, period_frames: f32 },
    /// `run` frames at full rate, then `stop` frames still, repeating from frame 1.
    StopGo { run: u64, stop: u64 },
    /// Full rate until step `at`, then the reverse rate.
    Reverse { at: u64 },
    /// `before` up to step `at`, `after` (re-indexed from 0) from there: a profile that
    /// changes mid-pass.
    Switch { at: u64, before: &'static TurnProfile, after: &'static TurnProfile },
}

impl TurnProfile {
    /// The rate of step `i` (0-based), in units of `turntable_step_rad`.
    fn rate(&self, i: u64, turn_every: u64) -> f32 {
        match self {
            TurnProfile::Constant => {
                let every = turn_every.max(1);
                if every <= 1 {
                    1.0
                } else if (i + 1) % every == 0 {
                    // The jump lands on the same frame as the original cumulative angle.
                    every as f32
                } else {
                    0.0
                }
            }
            TurnProfile::Uneven { amp, period_frames } => 1.0 + amp * (std::f32::consts::TAU * i as f32 / period_frames.max(1.0)).sin(),
            TurnProfile::StopGo { run, stop } => {
                let (run, stop) = (*run, *stop);
                let cycle = run.saturating_add(stop).max(1);
                if i % cycle < run {
                    1.0
                } else {
                    0.0
                }
            }
            TurnProfile::Reverse { at } => {
                if i >= *at {
                    -1.0
                } else {
                    1.0
                }
            }
            TurnProfile::Switch { at, before, after } => {
                if i < *at {
                    before.rate(i, turn_every)
                } else {
                    after.rate(i - at, turn_every)
                }
            }
        }
    }
}

/// The device time stamp of `frame_index` under `motion`: `period_ms` a frame, or the
/// alternating gaps of [`MockMotion::uneven_period_ms`] when set (frame 1 carries the first
/// value, the gap before frame `i` from 2 on is the first value for even `i`, the second for
/// odd `i`).
pub fn frame_timestamp_ms(motion: &MockMotion, frame_index: u64) -> u64 {
    match motion.uneven_period_ms {
        None => frame_index * motion.period_ms,
        Some((a, b)) => {
            let i = frame_index.max(1);
            a + (i / 2) * a + (i.saturating_sub(1) / 2) * b
        }
    }
}

/// The gap before `frame_index`, ms: what the IMU rate divides by.
fn frame_gap_ms(motion: &MockMotion, frame_index: u64) -> u64 {
    match motion.uneven_period_ms {
        None => motion.period_ms,
        Some((a, b)) => {
            if frame_index <= 1 || frame_index % 2 == 0 {
                a
            } else {
                b
            }
        }
    }
}

/// The cumulative turntable angle after `step` frames (0-based steps): `turntable_step_rad`
/// times the sum of the per-frame rates before it. With [`TurnProfile::Constant`] this is
/// the original cumulative angle, bit for bit.
pub fn turned_angle(m: &MockMotion, step: u64) -> f32 {
    let mut sum = 0.0f32;
    for i in 0..step {
        sum += m.turn_profile.rate(i, m.turn_every);
    }
    sum * m.turntable_step_rad
}

/// The cumulative turntable angle `step` frames after the first, `step` fractional: within a
/// frame the angle moves linearly at that frame's rate. At whole steps this is [`turned_angle`]
/// bit for bit; before the first frame it is 0.
pub fn turned_angle_at(m: &MockMotion, step: f32) -> f32 {
    if step < 0.0 {
        return 0.0;
    }
    let whole = step.floor() as u64;
    let frac = step - whole as f32;
    let mut sum = 0.0f32;
    for i in 0..whole {
        sum += m.turn_profile.rate(i, m.turn_every);
    }
    if frac > 0.0 {
        sum += frac * m.turn_profile.rate(whole, m.turn_every);
    }
    sum * m.turntable_step_rad
}

/// The frame step (frames after the first, fractional) at device time `ts`, inverting
/// [`frame_timestamp_ms`]. Before the first frame it extrapolates linearly (negative).
fn step_at_time(motion: &MockMotion, ts: u64) -> f32 {
    match motion.uneven_period_ms {
        None => ts as f32 / motion.period_ms.max(1) as f32 - 1.0,
        Some((a, b)) => {
            let stamp = |i: u64| a + (i / 2) * a + (i.saturating_sub(1) / 2) * b;
            if ts < a {
                return ts as f32 / a.max(1) as f32 - 1.0;
            }
            let mut i = ((2 * ts) / (a + b).max(1)).max(1);
            while i > 1 && stamp(i) > ts {
                i -= 1;
            }
            while stamp(i + 1) <= ts {
                i += 1;
            }
            let frac = (ts - stamp(i)) as f32 / (stamp(i + 1) - stamp(i)).max(1) as f32;
            (i - 1) as f32 + frac
        }
    }
}

/// The vase's centre in the turntable frame (its offset, [`MockMotion::vase_offset_mm`]).
pub fn vase_center(m: &MockMotion) -> glam::Vec2 {
    glam::Vec2::new(m.vase_offset_mm[0], m.vase_offset_mm[1])
}

/// A held scanner's motion in a turntable pass: smooth swings of the view direction about the
/// turntable's centre (yaw and elevation) and of the distance, each a sine over its own period.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MockSway {
    /// Yaw swing about the turntable axis, degrees either side of the start view.
    pub yaw_deg: f32,
    /// Elevation swing, degrees either side of the turntable view's elevation.
    pub elevation_deg: f32,
    /// Distance swing, mm either side of the turntable view's distance.
    pub distance_mm: f32,
    /// Frames per yaw swing (elevation and distance use 1.7x and 2.3x this period).
    pub period_frames: f32,
}

impl Default for MockSway {
    fn default() -> Self {
        // A hand drifting about 1 degree a frame at most.
        Self { yaw_deg: 15.0, elevation_deg: 6.0, distance_mm: 20.0, period_frames: 90.0 }
    }
}

impl MockSway {
    /// (yaw rad, elevation deg, distance mm) of the held scanner at `step` frames after the first.
    fn view(&self, step: f32) -> (f32, f32, f32) {
        let tau = std::f32::consts::TAU;
        let p = self.period_frames.max(1.0);
        (
            (self.yaw_deg * (tau * step / p).sin()).to_radians(),
            TURNTABLE_ELEVATION_DEG + self.elevation_deg * (tau * step / (1.7 * p)).sin(),
            TURNTABLE_DISTANCE_MM + self.distance_mm * (tau * step / (2.3 * p)).sin(),
        )
    }
}

impl Default for MockMotion {
    fn default() -> Self {
        // A manual turntable turned by hand: ~18 degrees a second (a turn in 20 s) at 15 fps.
        Self {
            orbit_step_rad: ORBIT_STEP_RAD,
            turntable_step_rad: 1.2f32.to_radians(),
            period_ms: 66,
            uneven_period_ms: None,
            disturb_frames: None,
            late_color_every: None,
            hand_turn: None,
            table_markers: 0,
            platter_height_mm: 8.,
            turn_every: 0,
            sway: None,
            smooth_textured_vase: false,
            vase_offset_mm: [0.0, 0.0],
            vase_box_mm: [0.0, 0.0],
            spin_cue_only_on_object: false,
            texture_cell_mm: 7.0,
            texture_contrast: 1.0,
            static_clutter: false,
            turn_profile: TurnProfile::Constant,
            depth_noise_mm: 0.0,
            camera_distance_mm: None,
            camera_elevation_deg: None,
            paper: 0,
            hybrid_fringe_gap_ms: 0,
            weak_texture: None,
            texture_repeat_cells: 0,
            part: MockPart::default(),
            dark_platter: false,
            still_things: &[],
            noise_seed: 0,
        }
    }
}

/// Identifies the simulator's recorded streams (`capture.json` `stream.format`).
pub const MOCK_STREAM_FORMAT: &str = "scancraft-mock-v1";
/// Name of the simulator's calibration file in a pass's `calibration/` folder.
pub const MOCK_CALIBRATION_FILE: &str = "mock.json";
const MAIN_MAGIC: &[u8; 4] = b"SCMK";
const RGB_MAGIC: &[u8; 4] = b"SCMC";
const RECORD_VERSION: u8 = 1;
/// Record version with the Hybrid HD stripe images appended (flag 8): step count u8, then the
/// left and right stripe images, u8[w*h] each. Version 1 records still decode.
const RECORD_VERSION_FRINGES: u8 = 2;

/// What the simulator's recorded streams need to be decoded: the depth camera, the IR pair and
/// the colour camera (as a real scanner's downloaded calibration files would give them).
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct MockCalibration {
    pub depth_intrinsics: PinholeIntrinsics,
    pub stereo: scancraft_core::StereoRig,
    pub color: ColorCamera,
}

impl MockCalibration {
    fn of(rig: &CameraRig) -> Self {
        Self { depth_intrinsics: rig.intrinsics, stereo: rig.stereo_rig(), color: (*rig.color_camera).clone() }
    }
}

impl MockDevice {
    pub fn new(transport: DeviceTransport) -> Self {
        let (imu_tx, _) = broadcast::channel(128);
        Self {
            info: DeviceInfo {
                imu_to_sensor: None,
                vendor: "ScanCraft Simulation".to_string(),
                model: "Virtual Pro 3D".to_string(),
                serial_number: "SIM-SCAN-001".to_string(),
                firmware_version: "v1.0.0-mock".to_string(),
                active_transport: transport,
                depth_resolution: (640, 512),
                rgb_resolution: Some((640, 512)),
                recommended_distance_range_mm: (150.0, 400.0),
            },
            capabilities: ScannerCapabilities {
                has_rgb_camera: true,
                has_imu: true,
                has_hardware_turntable_control: true,
                supported_laser_modes: vec!["Cross Blue".to_string(), "Parallel Infrared".to_string()],
                supports_single_shot: true,
                supports_continuous_scan: true,
                supports_marker_tracking: true,
                supports_feature_tracking: true,
                supported_transports: vec!["Virtual".to_string()],
                manual_exposure: true,
                camera_control: Vec::new(),
                color_off: Vec::new(),
                // The simulator takes a laser power in the laser modes (when a test offers them).
                laser_settings: [crate::modes::LightSource::CrossLines, crate::modes::LightSource::SingleLine]
                    .into_iter()
                    .flat_map(|l| crate::modes::TrackingMode::ALL.map(|t| (l, t, crate::LaserSetting::Power, crate::CameraControl::Live)))
                    .collect(),
                laser_exposure_auto: Vec::new(),
                modes: crate::modes::ModeSupport {
                    light_sources: vec![(crate::modes::LightSource::FullFieldHd, crate::modes::Availability::Available)],
                    // Marker and Global Marker tracking: the stickers on the turntable, seen by a
                    // rectified IR pair.
                    tracking_modes: vec![
                        (crate::modes::TrackingMode::Feature, crate::modes::Availability::Available),
                        (crate::modes::TrackingMode::Marker, crate::modes::Availability::Available),
                        (crate::modes::TrackingMode::GlobalMarker, crate::modes::Availability::Available),
                    ],
                    object_types: vec![(crate::modes::ObjectType::General, crate::modes::Availability::Available)],
                    combinations: Vec::new(),
                    info: Default::default(),
                },
            },
            streaming: Arc::new(AtomicBool::new(false)),
            preview_streaming: Arc::new(AtomicBool::new(false)),
            scan_stop: None,
            paused: Arc::new(AtomicBool::new(false)),
            imu_tx,
            recording: None,
            recording_files: Vec::new(),
            motion: MockMotion::default(),
            fail_after_frames: None,
            stream_probe: None,
            orbit_frames: None,
            number_offset: None,
            pace: None,
            progress: crate::events::Progress::default(),
            keys: None,
        }
    }

    /// The simulator with another motion (tests: faster turntables, other frame rates).
    pub fn with_motion(mut self, motion: MockMotion) -> Self {
        self.motion = motion;
        self
    }

    /// Report `modes` instead of the simulator's own table, and start them (`MockDriver`'s
    /// development override; the conformance kit keeps the honest default).
    pub fn with_mode_support(mut self, modes: crate::modes::ModeSupport) -> Self {
        self.capabilities.modes = modes;
        self
    }

    /// Tests: `light` with `tracking` scans without colour frames, as some modes do on some links
    /// (`ScannerCapabilities::color_off`), with `why` as the reason the device gives.
    pub fn with_color_off(mut self, light: crate::modes::LightSource, tracking: crate::modes::TrackingMode, why: &str) -> Self {
        self.capabilities.color_off.push((light, tracking, why.to_string()));
        self
    }

    /// Tests: the scan's frame stream ends by itself after `frames` frames, without a Stop (a
    /// device error, a dropped connection, a wedged stream): the frame channel simply closes.
    pub fn with_frame_limit(mut self, frames: u64) -> Self {
        self.fail_after_frames = Some(frames);
        self
    }

    /// Tests: each scan stream carries on where the previous one stopped (frame indices, so the
    /// handheld orbit and the turntable keep moving between captures, as a scanner in a hand
    /// does) instead of starting again at frame 1. Truth: [`MockDevice::scan_truth`] of the
    /// frame index the frame carries.
    pub fn with_continuing_orbit(mut self) -> Self {
        self.orbit_frames = Some(Arc::new(std::sync::atomic::AtomicU64::new(0)));
        self
    }

    /// Tests: [`with_continuing_orbit`](Self::with_continuing_orbit) with the frame counter held
    /// by the test, which can move it between captures (the scanner put down and picked up
    /// somewhere else on its orbit).
    pub fn with_orbit_counter(mut self, counter: Arc<std::sync::atomic::AtomicU64>) -> Self {
        self.orbit_frames = Some(counter);
        self
    }

    /// Tests: the frame number a stream sends is the orbit counter minus `offset`, so setting
    /// `offset` to the counter's value between two captures restarts the numbering in the second
    /// session while the device clock (`timestamp_ms`) and the scene carry on — as a real
    /// driver's do, numbering frames from the start of each stream. With the default mock (no
    /// orbit counter) the whole frame, clock included, starts again instead.
    pub fn with_frame_number_offset(mut self, offset: Arc<std::sync::atomic::AtomicU64>) -> Self {
        self.number_offset = Some(offset);
        self
    }

    /// Tests: a scan stream sends its `n`th frame once `pace` is at least `n`, without waiting for the frame
    /// period. A test that raises it as frames are processed gets the same frames on a busy computer as
    /// on a free one, where the app would else leave some out. `u64::MAX`: at the frame period, as without.
    pub fn with_pace(mut self, pace: Arc<std::sync::atomic::AtomicU64>) -> Self {
        self.pace = Some(pace);
        self
    }

    /// Tests: `probe` is set while a scan stream is open: `start_scan` sets it and `stop_scan` /
    /// `disconnect` clear it. A stream that ends by itself (frame limit) does not clear it —
    /// the probe reports what the device was told, not whether frames still arrive. It is how a
    /// test sees that a Stop left the scanner idle when the app's task order let the stop reach
    /// the device before the start did.
    pub fn with_stream_probe(mut self, probe: Arc<AtomicBool>) -> Self {
        self.stream_probe = Some(probe);
        self
    }

    /// Tests: gives the simulator scanner buttons. A key sent on the returned sender reaches every
    /// [`ScannerDevice::key_events`] receiver, as a press in a real scanner's frames does.
    pub fn with_keys(mut self) -> (Self, broadcast::Sender<crate::events::ScannerKey>) {
        let (tx, _) = broadcast::channel(16);
        self.keys = Some(tx.clone());
        (self, tx)
    }

    fn render_depth_ir(rig: &CameraRig) -> (DepthMap, RgbImage) {
        let (depth, ir, _) = Self::render_depth_ir_at(rig, &SceneState::default(), false, 0);
        (depth, ir)
    }

    /// Depth and left IR image of `scene` from `rig`, and with `stereo` the right IR image too.
    fn render_depth_ir_at(rig: &CameraRig, scene: &SceneState, stereo: bool, frame_index: u64) -> (DepthMap, RgbImage, Option<RgbImage>) {
        let (w, h) = (rig.width, rig.height);
        let len = (w * h) as usize;
        let mut depth_data = vec![0u16; len];
        let mut ir_data = vec![16u8; len];
        let orig = rig.sensor_pose.translation;

        for y in 0..h {
            for x in 0..w {
                let dir = rig.ray_dir(x, y);
                let hit = trace_scene_at(orig, dir, scene);
                let idx = (y * w + x) as usize;
                if let Some(hit_info) = hit.filter(|h| !scene.no_depth(h)) {
                    let t = hit_info.t + depth_noise(scene, x, y, frame_index);
                    depth_data[idx] = (t / 0.1).round().clamp(1000.0, 60000.0) as u16;
                }
                ir_data[idx] = ir_pixel(rig, orig, x, y, 0.0, scene, hit);
            }
        }
        let right = stereo.then(|| {
            let origin = orig + rig.rot_mat * Vec3::new(MOCK_BASELINE_MM, 0.0, 0.0);
            let mut data = vec![16u8; len];
            for y in 0..h {
                for x in 0..w {
                    let hit = trace_scene_at(origin, rig.ray_dir_f(x as f32, y as f32, MOCK_RIGHT_CX_OFFSET), scene);
                    data[(y * w + x) as usize] = ir_pixel(rig, origin, x, y, MOCK_RIGHT_CX_OFFSET, scene, hit);
                }
            }
            RgbImage { width: w, height: h, channels: 1, data }
        });

        let depth = DepthMap::new(w, h, 0.1, depth_data).with_intrinsics(rig.intrinsics);
        let ir = RgbImage { width: w, height: h, channels: 1, data: ir_data };
        (depth, ir, right)
    }

    fn render_color_from_rig(rig: &CameraRig, timestamp_ms: u64) -> ColorFrame {
        Self::render_color_at(rig, &SceneState::default(), timestamp_ms)
    }

    fn render_color_at(rig: &CameraRig, scene: &SceneState, timestamp_ms: u64) -> ColorFrame {
        let cam = &rig.color_camera;
        let separate_geometry = rig.pop4_geometry;
        let (w, h) = if separate_geometry { (cam.width, cam.height) } else { (rig.width, rig.height) };
        // The POP 4 test view is traced at half resolution and enlarged 2x. Its delivered image
        // and calibration are still 1280x1024/f1565, without paying for 1.3 M scene rays per
        // frame. This is a projection test rig, not a native-resolution render: the tracker's
        // half-resolution image and feature density differ from the equal-camera mock.
        let scale = if separate_geometry { 2 } else { 1 };
        let render_cam = if separate_geometry { cam.scaled(w / scale, h / scale) } else { cam.as_ref().clone() };
        let (rw, rh) = (w / scale, h / scale);
        let mut small = vec![0u8; (rw * rh * 3) as usize];
        let orig = rig.color_origin;

        for y in 0..rh {
            for x in 0..rw {
                // Keep the original ray path bit for bit while both cameras share their geometry.
                let dir = if separate_geometry { rig.color_ray_dir(&render_cam, x, y) } else { rig.ray_dir(x, y) };
                let hit = trace_scene_at(orig, dir, scene);
                let px = shade_rgb(hit, y, rh, scene);
                let off = ((y * rw + x) * 3) as usize;
                small[off] = px[0];
                small[off + 1] = px[1];
                small[off + 2] = px[2];
            }
        }
        let rgb_data = if separate_geometry {
            let mut enlarged = vec![0u8; (w * h * 3) as usize];
            for y in 0..h {
                for x in 0..w {
                    let from = ((y / scale) * rw + (x / scale)) as usize * 3;
                    let to = (y * w + x) as usize * 3;
                    enlarged[to..to + 3].copy_from_slice(&small[from..from + 3]);
                }
            }
            enlarged
        } else {
            small
        };

        ColorFrame {
            image: RgbImage { width: w, height: h, channels: 3, data: rgb_data },
            jpeg: None,
            timestamp_ms,
            camera: Some(rig.color_camera.clone()),
        }
    }

    /// Renders a complete synchronized multi-object turntable view (depth, IR, calibrated RGB, and
    /// sensor pose) for simulator capture and offline AI test project generation.
    pub fn render_synthetic_frame(width: u32, height: u32, yaw_rad: f32, timestamp_ms: u64) -> SyntheticFrame {
        let rig = CameraRig::new(width, height, yaw_rad);
        let (depth, ir) = Self::render_depth_ir(&rig);
        let color = Self::render_color_from_rig(&rig, timestamp_ms);
        SyntheticFrame {
            depth,
            ir,
            color,
            sensor_pose: rig.sensor_pose,
        }
    }

    /// Generate a synthetic depth map and IR camera image of the multi-object turntable scene.
    pub fn generate_synthetic_scan(width: u32, height: u32, yaw_rad: f32) -> (DepthMap, RgbImage) {
        let rig = CameraRig::new(width, height, yaw_rad);
        Self::render_depth_ir(&rig)
    }

    /// Generates a calibrated synthetic RGB frame of the multi-object scene.
    pub fn generate_synthetic_color(depth: &DepthMap, yaw_rad: f32, timestamp_ms: u64) -> ColorFrame {
        let rig = CameraRig::new(depth.width, depth.height, yaw_rad);
        Self::render_color_from_rig(&rig, timestamp_ms)
    }

    /// The camera and scene of scan frame `frame_index` (from 1) under `config`: handheld passes
    /// orbit the static desk scene; turntable passes (`ScanConfig::turntable_mode`) look at the
    /// turntable from a fixed place, with the turntable turning and a static table around it.
    fn scan_view(config: &ScanConfig, motion: &MockMotion, frame_index: u64) -> (CameraRig, SceneState, bool) {
        Self::scan_view_at(config, motion, frame_index.saturating_sub(1) as f32, frame_index)
    }

    /// The camera and scene `step` frames after the first under `config` (`step` may be
    /// fractional: between two frames, for the Hybrid HD stripes that show an earlier instant).
    /// `frame_index` is the integer frame the instant belongs to (for `disturb_frames`). At whole
    /// steps this is [`scan_view`](Self::scan_view) bit for bit.
    fn scan_view_at(config: &ScanConfig, motion: &MockMotion, step: f32, frame_index: u64) -> (CameraRig, SceneState, bool) {
        let scene_of = |angle: f32, view_yaw: f32| SceneState {
            angle,
            static_table: !motion.dark_platter,
            table_markers: motion.table_markers,
            platter_height_mm: motion.platter_height_mm,
            smooth_textured_vase: motion.smooth_textured_vase,
            vase_offset_mm: motion.vase_offset_mm,
            vase_box_mm: motion.vase_box_mm,
            spin_cue_only_on_object: motion.spin_cue_only_on_object,
            texture_cell_mm: motion.texture_cell_mm,
            texture_contrast: motion.texture_contrast,
            static_clutter: motion.static_clutter,
            view_yaw,
            depth_noise_mm: motion.depth_noise_mm,
            paper: motion.paper,
            weak_texture: motion.weak_texture,
            texture_repeat_cells: motion.texture_repeat_cells,
            part: motion.part,
            dark_platter: motion.dark_platter,
            still_things: motion.still_things,
        };
        let (mut rig, scene, turntable) = if !config.turntable_mode.is_turntable() {
            match motion.hand_turn {
                Some((from, to)) => {
                    // Hand steps completed by `step`: the whole frames of the window up to the
                    // current one, plus the fraction of the step being entered.
                    let k = step.floor() as i64;
                    let whole = if k >= 1 {
                        (2..=(k + 1)).filter(|f| *f >= from as i64 && *f <= to as i64).count() as f32
                    } else {
                        0.0
                    };
                    let frac = step - k as f32;
                    let entering = k + 2;
                    let part = if frac > 0.0 && entering >= from as i64 && entering <= to as i64 { frac } else { 0.0 };
                    let hand_steps = whole + part;
                    // The hand turns by the profile; `turn_every` keeps its turntable meaning only.
                    let angle = turned_angle_at(&MockMotion { turn_every: 0, ..*motion }, hand_steps);
                    let scene = scene_of(angle, 0.0);
                    let dist = motion.camera_distance_mm.unwrap_or(280.0);
                    (CameraRig::looking(640, 512, (step - hand_steps) * motion.orbit_step_rad, ORBIT_ELEVATION_DEG, dist), scene, false)
                }
                None => (
                    CameraRig::looking(640, 512, step * motion.orbit_step_rad, ORBIT_ELEVATION_DEG, motion.camera_distance_mm.unwrap_or(280.0)),
                    SceneState { paper: motion.paper, ..SceneState::default() },
                    false,
                ),
            }
        } else {
            let angle = turned_angle_at(motion, step);
            let (yaw, elevation, distance) = motion.sway.map_or(
                (
                    0.0,
                    motion.camera_elevation_deg.unwrap_or(if motion.dark_platter { DARK_PLATTER_ELEVATION_DEG } else { TURNTABLE_ELEVATION_DEG }),
                    motion.camera_distance_mm.unwrap_or(TURNTABLE_DISTANCE_MM),
                ),
                |s| s.view(step),
            );
            // The clutter azimuth is the rig's base yaw (0.0), not the per-frame swayed yaw:
            // the clutter is world-static, so with `sway` it must not rotate with the camera
            // (review finding F8). Without sway the two are the same, so existing scenes are
            // bit-identical.
            let scene = scene_of(angle, 0.0);
            (CameraRig::looking(640, 512, yaw, elevation, distance), scene, true)
        };
        if motion.disturb_frames.is_some_and(|(a, b)| (a..=b).contains(&frame_index)) {
            rig.sensor_pose.translation.x += 90.0;
        }
        (rig, scene, turntable)
    }

    /// Ground truth of scan frame `frame_index`: the sensor pose in the frame of what is scanned
    /// (the desk scene; for a turntable pass the turntable, which turns under the fixed sensor).
    pub fn scan_truth(config: &ScanConfig, motion: &MockMotion, frame_index: u64) -> Transform {
        let (rig, scene, _) = Self::scan_view(config, motion, frame_index);
        // turntable <- world (a turn by -angle about z), then world <- sensor.
        let q = Quat::from_rotation_z(-scene.angle);
        Transform::from_rotation_translation((q * rig.sensor_pose.rotation).normalize(), q * rig.sensor_pose.translation)
    }

    /// Everything the simulator sends for scan frame `frame_index` (from 1) under `config`.
    pub fn scan_frame(config: &ScanConfig, motion: &MockMotion, frame_index: u64) -> SensorFrame {
        Self::scan_frame_geometry(config, motion, frame_index, false)
    }

    /// The same frame with the POP 4's real depth/colour image sizes and focal lengths. Tests of
    /// projection-dependent rules use this; [`scan_frame`](Self::scan_frame) keeps the original
    /// equal-size cameras.
    pub fn scan_frame_with_pop4_cameras(config: &ScanConfig, motion: &MockMotion, frame_index: u64) -> SensorFrame {
        Self::scan_frame_geometry(config, motion, frame_index, true)
    }

    fn scan_frame_geometry(config: &ScanConfig, motion: &MockMotion, frame_index: u64, pop4: bool) -> SensorFrame {
        let (mut rig, scene, turntable) = Self::scan_view(config, motion, frame_index);
        if pop4 {
            rig.use_pop4_geometry();
        }
        let ts = frame_timestamp_ms(motion, frame_index);
        let noise_index = frame_index.wrapping_add(motion.noise_seed.wrapping_mul(1_000_003));
        // An IR pair for marker tracking (the dots are placed in it) and for Hybrid HD, whose
        // depth is matched on the host from the pair: the real scanner sends both images.
        // Cross Lines + Color / Feature stream the laser lines and a dot pattern in one frame
        // (format 7): the dots are a second IR pair of the same instant, and host stereo runs on
        // it, so the pair needs its right image too. The mock renders one scene through one rig,
        // so the dots pair is the same images as the line pair and `dots_to_ir` stays None (the
        // same frame).
        let lines_with_dots = config.light == crate::modes::LightSource::CrossLines
            && matches!(config.tracking, crate::modes::TrackingMode::Color | crate::modes::TrackingMode::Feature);
        let hybrid = config.light == crate::modes::LightSource::HybridHd;
        let stereo = lines_with_dots
            || matches!(config.tracking, crate::modes::TrackingMode::Marker | crate::modes::TrackingMode::GlobalMarker)
            || hybrid;
        let emit_color = config.color_texture || config.tracking == crate::modes::TrackingMode::Color;
        // Hybrid HD sends no on-device depth on the real scanner; the simulator keeps its own
        // depth map (truth for tests) and fills the dot pair and the stripe pairs from its
        // virtual projector (`mock_hybrid`).
        let (depth, ir, right, fringes) = if hybrid {
            // The stripes may show the scene `hybrid_fringe_gap_ms` before the dots.
            let earlier = (motion.hybrid_fringe_gap_ms > 0).then(|| {
                let step = step_at_time(motion, ts.saturating_sub(motion.hybrid_fringe_gap_ms)).max(0.0);
                let (mut rig, scene, turntable) = Self::scan_view_at(config, motion, step, step.floor() as u64 + 1);
                if pop4 {
                    rig.use_pop4_geometry();
                }
                (rig, scene, turntable)
            });
            let (depth, left, right, fringes) = mock_hybrid::render(&rig, &scene, noise_index, earlier.as_ref().map(|(r, s, _)| (r, s)));
            (depth, left, Some(right), Some(fringes))
        } else {
            let (depth, ir, right) = Self::render_depth_ir_at(&rig, &scene, stereo, noise_index);
            (depth, ir, right, None)
        };
        let color = emit_color.then(|| Self::render_color_at(&rig, &scene, ts));
        // The IMU measures the scanner: it turns with an orbit and stands still on a turntable
        // (unless held: `MockMotion::sway`).
        let (rate, yaw) = if let (true, Some(sway)) = (turntable, motion.sway) {
            let step = frame_index.saturating_sub(1) as f32;
            let (y0, y1) = (sway.view(step).0, sway.view(step + 1.0).0);
            ((y1 - y0) * 1000.0 / frame_gap_ms(motion, frame_index).max(1) as f32, y0)
        } else if turntable { (0.0, 0.0) } else { (motion.orbit_step_rad * 1000.0 / frame_gap_ms(motion, frame_index).max(1) as f32, step_angle(frame_index, motion.orbit_step_rad)) };
        let imu_sample = ImuSample {
            timestamp_ms: ts,
            orientation: rig.sensor_pose.rotation,
            angular_velocity: Vec3::new(0.0, 0.0, rate),
            linear_acceleration: Vec3::new(0.0, 0.0, 1.0),
            euler_degrees: Vec3::new(0.0, 0.0, yaw.to_degrees()),
        };
        let mut frame = SensorFrame::new(frame_index, ts);
        frame.depth = Some(depth);
        frame.color = color;
        frame.ir = Some(IrImages { left: ir, right, rectified: true, rig: Some(Arc::new(rig.stereo_rig())) });
        frame.fringes = fringes;
        if lines_with_dots {
            frame.dots = frame.ir.clone();
        }
        frame.imu = Some(imu_sample);
        frame
    }

    /// Test helper: per left-image pixel of Hybrid HD scan frame `frame_index`, whether the
    /// surface seen there is lit by the simulated projector and visible from the right camera
    /// too (the surface the depth quality is judged on). None for other modes.
    pub fn scan_hybrid_lit(config: &ScanConfig, motion: &MockMotion, frame_index: u64) -> Option<Vec<bool>> {
        (config.light == crate::modes::LightSource::HybridHd).then(|| {
            let (rig, scene, _) = Self::scan_view(config, motion, frame_index);
            mock_hybrid::lit_pixels(&rig, &scene)
        })
    }

    /// Which object the colour camera sees at each pixel of scan frame `frame_index` (from 1):
    /// the exact silhouettes, for truth masks in tests and benchmarks of the live AI mask.
    pub fn scan_object_image(config: &ScanConfig, motion: &MockMotion, frame_index: u64) -> ObjectImage {
        let (rig, scene, _) = Self::scan_view(config, motion, frame_index);
        let (w, h) = (rig.width, rig.height);
        let mut ids = vec![0u8; (w * h) as usize];
        for y in 0..h {
            for x in 0..w {
                if let Some(hit) = trace_scene_at(rig.color_origin, rig.ray_dir(x, y), &scene) {
                    ids[(y * w + x) as usize] = MockObject::of(hit.material) as u8;
                }
            }
        }
        ObjectImage { width: w, height: h, ids }
    }

    /// The calibration a recording of this simulator needs ([`decode_recording`]).
    pub fn calibration() -> MockCalibration {
        MockCalibration::of(&CameraRig::new(640, 512, 0.0))
    }
}

fn step_angle(frame_index: u64, step: f32) -> f32 {
    frame_index.saturating_sub(1) as f32 * step
}

fn put_u32(out: &mut Vec<u8>, v: u32) {
    out.extend_from_slice(&v.to_le_bytes());
}

fn put_u64(out: &mut Vec<u8>, v: u64) {
    out.extend_from_slice(&v.to_le_bytes());
}

fn put_f32s(out: &mut Vec<u8>, v: &[f32]) {
    for x in v {
        out.extend_from_slice(&x.to_le_bytes());
    }
}

/// Waits until a scan stream that has sent `sent` frames may send the next one ([`MockDevice::with_pace`]).
async fn next_frame(pace: Option<&std::sync::atomic::AtomicU64>, sent: u64, ticker: &mut tokio::time::Interval) {
    loop {
        match pace.map_or(u64::MAX, |p| p.load(Ordering::SeqCst)) {
            u64::MAX => {
                ticker.tick().await;
                return;
            }
            allowed if sent < allowed => return,
            _ => tokio::time::sleep(Duration::from_millis(2)).await,
        }
    }
}

/// One recorded main-stream record (depth, IR pair, IMU, Hybrid HD stripes) of the simulator's
/// wire format.
pub fn encode_main_record(frame: &SensorFrame) -> Vec<u8> {
    let depth = frame.depth.as_ref();
    let ir = frame.ir.as_ref();
    let (w, h) = depth.map_or((0, 0), |d| (d.width, d.height));
    let mut payload = Vec::with_capacity((w * h * 4) as usize + 128);
    let fringes = frame.fringes.as_ref().filter(|f| {
        !f.left.is_empty() && f.left.len() == f.right.len() && f.left.len() <= 255 && f.left.iter().chain(f.right.iter()).all(|i| i.width == w && i.height == h && i.channels == 1)
    });
    payload.push(if fringes.is_some() { RECORD_VERSION_FRINGES } else { RECORD_VERSION });
    put_u64(&mut payload, frame.frame_index);
    put_u64(&mut payload, frame.timestamp_ms);
    put_u32(&mut payload, w);
    put_u32(&mut payload, h);
    put_f32s(&mut payload, &[depth.map_or(0.1, |d| d.scale_mm)]);
    let right = ir.and_then(|i| i.right.as_ref()).filter(|r| r.width == w && r.height == h && r.channels == 1);
    let left = ir.map(|i| &i.left).filter(|l| l.width == w && l.height == h && l.channels == 1);
    let flags = left.is_some() as u8 | (right.is_some() as u8) << 1 | (frame.imu.is_some() as u8) << 2 | (fringes.is_some() as u8) << 3;
    payload.push(flags);
    if let Some(d) = depth {
        for v in &d.data {
            payload.extend_from_slice(&v.to_le_bytes());
        }
    }
    for img in [left, right].into_iter().flatten() {
        payload.extend_from_slice(&img.data);
    }
    if let Some(imu) = &frame.imu {
        put_u64(&mut payload, imu.timestamp_ms);
        put_f32s(&mut payload, &imu.orientation.to_array());
        put_f32s(&mut payload, &imu.angular_velocity.to_array());
        put_f32s(&mut payload, &imu.linear_acceleration.to_array());
        put_f32s(&mut payload, &imu.euler_degrees.to_array());
    }
    if let Some(f) = fringes {
        payload.push(f.left.len() as u8);
        for img in f.left.iter().chain(f.right.iter()) {
            payload.extend_from_slice(&img.data);
        }
    }
    frame_record(MAIN_MAGIC, payload)
}

/// One recorded colour-stream record of the simulator's wire format.
pub fn encode_rgb_record(color: &ColorFrame) -> Vec<u8> {
    let img = &color.image;
    let mut payload = Vec::with_capacity(img.data.len() + 32);
    payload.push(RECORD_VERSION);
    put_u64(&mut payload, color.timestamp_ms);
    put_u32(&mut payload, img.width);
    put_u32(&mut payload, img.height);
    payload.push(img.channels);
    payload.extend_from_slice(&img.data);
    frame_record(RGB_MAGIC, payload)
}

fn frame_record(magic: &[u8; 4], payload: Vec<u8>) -> Vec<u8> {
    let mut out = Vec::with_capacity(payload.len() + 8);
    out.extend_from_slice(magic);
    put_u32(&mut out, payload.len() as u32);
    out.extend_from_slice(&payload);
    out
}

/// Reads the simulator's records one after the other (`magic`, `u32` length, payload). A cut-off
/// last record (the recording ended mid-write) ends the iteration.
struct Records<'a> {
    bytes: &'a [u8],
    at: usize,
    magic: &'a [u8; 4],
}

impl<'a> Iterator for Records<'a> {
    type Item = &'a [u8];
    fn next(&mut self) -> Option<&'a [u8]> {
        let head = self.bytes.get(self.at..self.at + 8)?;
        if &head[..4] != self.magic {
            return None;
        }
        let len = u32::from_le_bytes([head[4], head[5], head[6], head[7]]) as usize;
        let payload = self.bytes.get(self.at + 8..self.at + 8 + len)?;
        self.at += 8 + len;
        Some(payload)
    }
}

struct Reader<'a> {
    b: &'a [u8],
    at: usize,
}

impl<'a> Reader<'a> {
    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        let s = self.b.get(self.at..self.at + n)?;
        self.at += n;
        Some(s)
    }
    fn u8(&mut self) -> Option<u8> {
        self.take(1).map(|s| s[0])
    }
    fn u32(&mut self) -> Option<u32> {
        self.take(4).map(|s| u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
    }
    fn u64(&mut self) -> Option<u64> {
        self.take(8).map(|s| u64::from_le_bytes(s.try_into().unwrap()))
    }
    fn f32(&mut self) -> Option<f32> {
        self.take(4).map(|s| f32::from_le_bytes([s[0], s[1], s[2], s[3]]))
    }
    fn vec3(&mut self) -> Option<Vec3> {
        Some(Vec3::new(self.f32()?, self.f32()?, self.f32()?))
    }
}

fn decode_main(payload: &[u8], cal: &MockCalibration) -> Option<SensorFrame> {
    let mut r = Reader { b: payload, at: 0 };
    let version = r.u8()?;
    if version != RECORD_VERSION && version != RECORD_VERSION_FRINGES {
        return None;
    }
    let (index, ts, w, h, scale, flags) = (r.u64()?, r.u64()?, r.u32()?, r.u32()?, r.f32()?, r.u8()?);
    let n = (w * h) as usize;
    let depth: Vec<u16> = r.take(n * 2)?.chunks_exact(2).map(|c| u16::from_le_bytes([c[0], c[1]])).collect();
    let left = if flags & 1 != 0 { Some(RgbImage { width: w, height: h, channels: 1, data: r.take(n)?.to_vec() }) } else { None };
    let right = if flags & 2 != 0 { Some(RgbImage { width: w, height: h, channels: 1, data: r.take(n)?.to_vec() }) } else { None };
    let imu = if flags & 4 != 0 {
        let t = r.u64()?;
        let q = Quat::from_xyzw(r.f32()?, r.f32()?, r.f32()?, r.f32()?);
        Some(ImuSample { timestamp_ms: t, orientation: q, angular_velocity: r.vec3()?, linear_acceleration: r.vec3()?, euler_degrees: r.vec3()? })
    } else {
        None
    };
    let mut frame = SensorFrame::new(index, ts);
    frame.depth = Some(DepthMap::new(w, h, scale, depth).with_intrinsics(cal.depth_intrinsics));
    frame.ir = left.map(|left| IrImages { left, right, rectified: true, rig: Some(Arc::new(cal.stereo.clone())) });
    frame.imu = imu;
    if version == RECORD_VERSION_FRINGES && flags & 8 != 0 {
        let steps = r.u8()? as usize;
        let image = |r: &mut Reader| -> Option<RgbImage> { Some(RgbImage { width: w, height: h, channels: 1, data: r.take(n)?.to_vec() }) };
        let mut fl = Vec::with_capacity(steps);
        let mut fr = Vec::with_capacity(steps);
        for _ in 0..steps {
            fl.push(image(&mut r)?);
        }
        for _ in 0..steps {
            fr.push(image(&mut r)?);
        }
        frame.fringes = Some(FringeImages { left: fl, right: fr });
    }
    Some(frame)
}

fn decode_rgb(payload: &[u8], cal: &MockCalibration) -> Option<ColorFrame> {
    let (timestamp_ms, image) = rgb_record(payload)?;
    Some(ColorFrame { image, jpeg: None, timestamp_ms, camera: Some(Arc::new(cal.color.clone())) })
}

fn rgb_record(payload: &[u8]) -> Option<(u64, RgbImage)> {
    let mut r = Reader { b: payload, at: 0 };
    if r.u8()? != RECORD_VERSION {
        return None;
    }
    let (ts, w, h, ch) = (r.u64()?, r.u32()?, r.u32()?, r.u8()?);
    let data = r.take((w * h * ch as u32) as usize)?.to_vec();
    Some((ts, RgbImage { width: w, height: h, channels: ch, data }))
}

/// Decodes a recording of the simulator: `calibration` is its `mock.json`, `main` the main
/// stream, `rgb` the colour stream (paired to depth frames by timestamp). Frames come in recorded
/// order through `each`; returning `false` stops.
pub fn decode_recording(calibration: &[u8], main: &[u8], rgb: Option<&[u8]>, each: impl FnMut(SensorFrame) -> bool) -> Result<usize, String> {
    decode_recording_paired(calibration, main, rgb, &|_| crate::ColorPick::Rule, each)
}

/// The pictures of a recorded colour stream of the simulator with their device times, in recorded
/// order, without the depth frames; returning `false` stops.
pub fn each_colour_picture(rgb: &[u8], mut each: impl FnMut(u64, RgbImage) -> bool) -> Result<(), String> {
    let rgb = crate::recording::container::unpack(rgb).map_err(|e| format!("the colour recording: {e}"))?;
    for (ts, image) in (Records { bytes: rgb.as_ref(), at: 0, magic: RGB_MAGIC }).filter_map(rgb_record) {
        if !each(ts, image) {
            break;
        }
    }
    Ok(())
}

/// [`decode_recording`] with the colour pairing of the live run: `pairing` gives, per depth
/// frame's device time stamp, the colour frame it had (or none). `ColorPick::Rule` pairs the
/// colour frame with the same time stamp.
pub fn decode_recording_paired(
    calibration: &[u8],
    main: &[u8],
    rgb: Option<&[u8]>,
    pairing: &dyn Fn(u64) -> crate::ColorPick,
    mut each: impl FnMut(SensorFrame) -> bool,
) -> Result<usize, String> {
    let cal: MockCalibration = serde_json::from_slice(calibration).map_err(|e| format!("{MOCK_CALIBRATION_FILE}: {e}"))?;
    // A compressed recording (`recording::container`) is unpacked first; a plain one is used as it is.
    let main = crate::recording::container::unpack(main).map_err(|e| format!("the main recording: {e}"))?;
    let main: &[u8] = main.as_ref();
    let rgb = rgb.map(crate::recording::container::unpack).transpose().map_err(|e| format!("the colour recording: {e}"))?;
    let rgb: Option<&[u8]> = rgb.as_deref();
    let colours: std::collections::HashMap<u64, &[u8]> = rgb
        .map(|b| Records { bytes: b, at: 0, magic: RGB_MAGIC }.filter_map(|p| Some((u64::from_le_bytes(p.get(1..9)?.try_into().ok()?), p))).collect())
        .unwrap_or_default();
    let mut n = 0;
    for payload in (Records { bytes: main, at: 0, magic: MAIN_MAGIC }) {
        let Some(mut frame) = decode_main(payload, &cal) else { continue };
        let wanted = match pairing(frame.timestamp_ms) {
            crate::ColorPick::Rule => Some(frame.timestamp_ms),
            crate::ColorPick::NoColor => None,
            crate::ColorPick::Frame(ts) => Some(ts),
        };
        frame.color = wanted.and_then(|ts| colours.get(&ts)).and_then(|p| decode_rgb(p, &cal));
        n += 1;
        if !each(frame) {
            break;
        }
    }
    Ok(n)
}

/// The device time stamps of a recorded main stream, in recorded order, without decoding the
/// frames: the stamp in every record's header. A record a full decode would skip (a wrong
/// version, a payload shorter than its own planes claim) is left out, so the list holds
/// exactly the frames [`decode_recording_paired`] would give. `main` is the whole stream (a
/// compressed recording is unpacked first, as the decode does).
pub fn recorded_frame_times(main: &[u8]) -> Result<Vec<u64>, String> {
    let main = crate::recording::container::unpack(main).map_err(|e| format!("the main recording: {e}"))?;
    let mut out = Vec::new();
    for payload in (Records { bytes: main.as_ref(), at: 0, magic: MAIN_MAGIC }) {
        // The header of `encode_main_record`: version, frame index, stamp, w, h, scale, flags.
        if payload.len() < 30 || (payload[0] != RECORD_VERSION && payload[0] != RECORD_VERSION_FRINGES) {
            continue;
        }
        let ts = u64::from_le_bytes(payload[9..17].try_into().unwrap());
        let (w, h) = (u32::from_le_bytes(payload[17..21].try_into().unwrap()), u32::from_le_bytes(payload[21..25].try_into().unwrap()));
        let flags = payload[29];
        let n = w as u64 * h as u64;
        let mut need = 30u64 + n * 2 + if flags & 1 != 0 { n } else { 0 } + if flags & 2 != 0 { n } else { 0 } + if flags & 4 != 0 { 60 } else { 0 };
        if payload[0] == RECORD_VERSION_FRINGES && flags & 8 != 0 {
            // The stripe step count sits right after the IMU block, then 2 * steps images.
            let steps = payload.get(need as usize).copied().unwrap_or(0) as u64;
            need += 1 + 2 * steps * n;
        }
        if need > payload.len() as u64 {
            continue;
        }
        out.push(ts);
    }
    Ok(out)
}

fn open_recorder(path: &std::path::Path, append: bool, stats: &Arc<crate::recording::RecordStats>, queue: usize) -> Option<crate::recording::RawRecorder> {
    match crate::recording::RawRecorder::open(path, append, stats.clone(), queue) {
        Ok(r) => Some(r),
        Err(e) => {
            log::warn!("simulator: cannot record to {}: {e}", path.display());
            None
        }
    }
}

#[async_trait]
impl ScannerDevice for MockDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn capabilities(&self) -> &ScannerCapabilities {
        &self.capabilities
    }

    async fn start_preview(&mut self) -> Result<mpsc::Receiver<PreviewFrame>, DriverError> {
        // A real scanner's preview start goes through the same stages as a scan's.
        self.progress.report(crate::events::StartStage::OpeningStream);
        self.progress.report(crate::events::StartStage::WaitingForFirstFrame);
        self.progress.report(crate::events::StartStage::Ready);
        let (tx, rx) = mpsc::channel(16);
        let streaming = Arc::clone(&self.preview_streaming);
        streaming.store(true, Ordering::SeqCst);

        tokio::spawn(async move {
            let mut ticker = interval(Duration::from_millis(66)); // ~15 FPS
            let mut frame_idx = 0u64;

            while streaming.load(Ordering::Relaxed) {
                ticker.tick().await;
                frame_idx += 1;
                let yaw = (frame_idx.saturating_sub(1) as f32) * ORBIT_STEP_RAD;
                let ts = frame_idx * 66;
                let frame = Self::render_synthetic_frame(320, 256, yaw, ts);

                let preview = PreviewFrame {
                    frame_index: frame_idx,
                    timestamp_ms: ts,
                    ir_image: Some(frame.ir),
                    rgb_image: Some(frame.color.image),
                    average_distance_mm: Some(265.0),
                    distance_samples_mm: frame.depth.distance_samples_mm(),
                    imu: Some(ImuSample {
                        timestamp_ms: ts,
                        orientation: frame.sensor_pose.rotation,
                        ..Default::default()
                    }),
                };

                if tx.send(preview).await.is_err() {
                    break;
                }
            }
        });

        Ok(rx)
    }

    async fn stop_preview(&mut self) -> Result<(), DriverError> {
        self.preview_streaming.store(false, Ordering::SeqCst);
        Ok(())
    }

    async fn start_scan(&mut self, config: &ScanConfig) -> Result<crate::ScanFrames, DriverError> {
        // Capabilities are a promise (conformance check "declared_modes"): a mode that is not
        // declared available must fail here instead of sending frames the app cannot interpret.
        let modes = &self.capabilities.modes;
        if !modes.can_scan(config.light, config.tracking, config.object) {
            return Err(DriverError::InvalidParameter(format!(
                "{} + {} + {} is not available on this device",
                config.light.label(),
                config.tracking.label(),
                config.object.label()
            )));
        }
        use crate::events::StartStage;
        // The stages a real scanner's start goes through, without its waits.
        if self.streaming.load(Ordering::SeqCst) {
            self.progress.report(StartStage::StoppingPreviousStream);
        }
        self.progress.report(StartStage::SwitchingMode { mode: config.light.label().to_string(), reload: false });
        self.progress.report(StartStage::OpeningStream);
        self.progress.report(StartStage::WaitingForFirstFrame);
        let (tx, rx) = mpsc::channel(16);
        let streaming = Arc::new(AtomicBool::new(true));
        // A new scan ends the previous one's frame loop.
        std::mem::replace(&mut self.streaming, streaming.clone()).store(false, Ordering::SeqCst);
        if let Some(stop) = self.scan_stop.take() {
            stop.send_replace(true);
        }
        let (scan_stop, mut stop_rx) = watch::channel(false);
        self.scan_stop = Some(scan_stop);
        self.preview_streaming.store(false, Ordering::SeqCst);
        if let Some(probe) = &self.stream_probe {
            probe.store(true, Ordering::SeqCst);
        }
        let paused = self.paused.clone();
        paused.store(false, Ordering::SeqCst);
        let mut config = config.clone();
        // A mode the capabilities list as scanning without colour sends none, as a real driver does.
        if self.capabilities.color_off_reason(config.light, config.tracking).is_some() {
            config.color_texture = false;
        }
        let motion = self.motion;
        let fail_after = self.fail_after_frames;
        let emit_color = config.color_texture || config.tracking == crate::modes::TrackingMode::Color;
        // Recording as a real scanner's driver does it: the wire records of every frame sent,
        // through the non-blocking writer.
        let target = self.recording.take();
        let main = target.as_ref().and_then(|t| open_recorder(&t.main, t.append, &t.main_stats, t.queue_bytes));
        let rgb = target.as_ref().filter(|_| emit_color).and_then(|t| open_recorder(&t.rgb, t.append, &t.rgb_stats, t.queue_bytes));
        self.recording_files = main.iter().chain(rgb.iter()).map(|r| r.path().to_path_buf()).collect();

        let orbit = self.orbit_frames.clone();
        let number_offset = self.number_offset.clone();
        let pace = self.pace.clone();
        tokio::spawn(async move {
            let mut ticker = interval(Duration::from_millis(motion.period_ms.max(1)));
            let mut sent = 0;
            let first = orbit.as_ref().map_or(0, |o| o.load(Ordering::SeqCst));
            let mut frame_idx = first;
            while streaming.load(Ordering::Relaxed) {
                // A stop is seen at once, also between frames and during a render: the frame
                // channel closes then, as a stopped device's stream does, whatever the load.
                tokio::select! {
                    biased;
                    _ = stop_rx.changed() => break,
                    _ = next_frame(pace.as_deref(), sent, &mut ticker) => {}
                }
                frame_idx += 1;
                if let Some(o) = &orbit {
                    o.store(frame_idx, Ordering::SeqCst);
                }
                // A device error: the stream ends by itself (the frame channel closes).
                if fail_after.is_some_and(|n| frame_idx - first > n) {
                    break;
                }
                // Paused like the POP 4: nothing is sent or recorded, the scene keeps moving.
                if paused.load(Ordering::Relaxed) {
                    if pace.as_ref().is_some_and(|p| p.load(Ordering::SeqCst) != u64::MAX) {
                        ticker.tick().await;
                    }
                    continue;
                }
                let cfg = config.clone();
                // A render left behind by a stop finishes on the blocking pool and is dropped.
                let raw_frame = tokio::select! {
                    biased;
                    _ = stop_rx.changed() => break,
                    result = tokio::task::spawn_blocking(move || Self::scan_frame(&cfg, &motion, frame_idx)) => match result {
                        Ok(frame) => frame,
                        Err(_) => break,
                    },
                };
                // A pause or stop that came during the render: that frame is not sent or recorded
                // either (a stop ends the loop at its condition).
                if paused.load(Ordering::Relaxed) || !streaming.load(Ordering::Relaxed) {
                    continue;
                }
                let mut raw_frame = raw_frame;
                // The number a stream sends may restart while the clock and the scene carry on
                // (before the recording, so a replay sees the numbers the live scan saw).
                if let Some(off) = &number_offset {
                    raw_frame.frame_index = frame_idx.saturating_sub(off.load(Ordering::SeqCst));
                }
                if let Some(rec) = &main {
                    rec.push(encode_main_record(&raw_frame));
                }
                if let (Some(rec), Some(c)) = (&rgb, &raw_frame.color) {
                    rec.push(encode_rgb_record(c));
                }
                if motion.late_color_every.is_some_and(|n| n > 0 && frame_idx % n == 0) {
                    raw_frame.color = None;
                }
                tokio::select! {
                    biased;
                    _ = stop_rx.changed() => break,
                    result = tx.send(raw_frame) => if result.is_err() { break; },
                }
                sent += 1;
            }
            // The recorders close here: the writer threads flush in the background.
        });

        self.progress.report(crate::events::StartStage::Ready);
        Ok(rx.into())
    }

    async fn pause_scan(&mut self) -> Result<(), DriverError> {
        self.paused.store(true, Ordering::SeqCst);
        Ok(())
    }

    async fn resume_scan(&mut self) -> Result<(), DriverError> {
        self.paused.store(false, Ordering::SeqCst);
        Ok(())
    }

    async fn stop_scan(&mut self) -> Result<(), DriverError> {
        self.progress.report(crate::events::StartStage::Stopping);
        self.streaming.store(false, Ordering::SeqCst);
        if let Some(stop) = &self.scan_stop {
            stop.send_replace(true);
        }
        if let Some(probe) = &self.stream_probe {
            probe.store(false, Ordering::SeqCst);
        }
        self.progress.report(crate::events::StartStage::Stopped);
        Ok(())
    }

    fn set_progress(&mut self, progress: Option<crate::events::ProgressSink>) {
        self.progress = crate::events::Progress::new(progress);
    }

    fn key_events(&self) -> Option<broadcast::Receiver<crate::events::ScannerKey>> {
        self.keys.as_ref().map(|k| k.subscribe())
    }

    fn imu_stream(&mut self) -> Option<broadcast::Receiver<ImuSample>> {
        Some(self.imu_tx.subscribe())
    }

    async fn set_parameter(&mut self, param: DeviceParam) -> Result<(), DriverError> {
        // A parameter the device cannot honour is an error, not a silent no-op (conformance check
        // "set_parameter_unsupported"): the app shows the error instead of pretending it worked.
        let caps = &self.capabilities;
        let unsupported = |what: &str| Err(DriverError::InvalidParameter(format!("{what} is not supported by this device")));
        match &param {
            // The simulator accepts exposure/gain as hints; the scene brightness is fixed.
            DeviceParam::DepthExposure(_) | DeviceParam::DepthGain(_) => Ok(()),
            DeviceParam::RgbExposure(_) | DeviceParam::RgbGain(_) => {
                if caps.has_rgb_camera { Ok(()) } else { unsupported("the RGB camera") }
            }
            DeviceParam::TurntableSpeed(_) | DeviceParam::TurntableRotationAngle(_) => {
                if caps.has_hardware_turntable_control { Ok(()) } else { unsupported("the turntable") }
            }
            DeviceParam::LaserPower(power) => {
                if caps.supported_laser_modes.is_empty() {
                    unsupported("laser power")
                } else if !(1..=10).contains(power) {
                    Err(DriverError::InvalidParameter(format!("laser power {power} is outside 1..=10")))
                } else {
                    Ok(())
                }
            }
            DeviceParam::LaserExposure(_) => unsupported("laser exposure"),
            DeviceParam::LaserMode(mode) => {
                if caps.supported_laser_modes.iter().any(|m| m == mode) {
                    Ok(())
                } else {
                    Err(DriverError::InvalidParameter(format!("laser mode {mode:?} is not supported")))
                }
            }
        }
    }

    async fn disconnect(&mut self) -> Result<(), DriverError> {
        self.streaming.store(false, Ordering::SeqCst);
        if let Some(stop) = &self.scan_stop {
            stop.send_replace(true);
        }
        if let Some(probe) = &self.stream_probe {
            probe.store(false, Ordering::SeqCst);
        }
        Ok(())
    }

    fn set_recording(&mut self, target: Option<crate::recording::RecordingTarget>) -> bool {
        self.recording = target;
        true
    }

    fn recording_info(&self, config: &ScanConfig) -> Option<crate::recording::RecordingInfo> {
        let calibration = serde_json::to_vec_pretty(&Self::calibration()).unwrap_or_default();
        Some(crate::recording::RecordingInfo {
            stream: serde_json::json!({
                "format": MOCK_STREAM_FORMAT,
                "main": "records 'SCMK' u32 length, payload: version u8 (1, or 2 with Hybrid HD stripes), frame index u64, timestamp ms u64, width u32, height u32, depth scale f32, flags u8 (1 left IR, 2 right IR, 4 IMU, 8 stripes), depth u16[w*h], IR u8[w*h] per image, IMU, then with flag 8: stripe steps u8 and the left and right stripe images u8[w*h] each",
                "rgb": "records 'SCMC' u32 length, payload: version u8, timestamp ms u64, width u32, height u32, channels u8, pixels",
                "width": 640,
                "height": 512,
                "turntable": config.turntable_mode.is_turntable(),
                "stereo_ir": matches!(config.tracking, crate::modes::TrackingMode::Marker | crate::modes::TrackingMode::GlobalMarker),
                "motion": { "orbit_step_rad": self.motion.orbit_step_rad, "turntable_step_rad": self.motion.turntable_step_rad, "period_ms": self.motion.period_ms, "table_markers": self.motion.table_markers, "turn_every": self.motion.turn_every, "sway": self.motion.sway.is_some(), "vase_offset_mm": self.motion.vase_offset_mm, "spin_cue_only_on_object": self.motion.spin_cue_only_on_object, "texture_cell_mm": self.motion.texture_cell_mm, "texture_contrast": self.motion.texture_contrast, "static_clutter": self.motion.static_clutter, "turn_profile": format!("{:?}", self.motion.turn_profile), "depth_noise_mm": self.motion.depth_noise_mm, "noise_seed": self.motion.noise_seed, "camera_distance_mm": self.motion.camera_distance_mm, "hybrid_fringe_gap_ms": self.motion.hybrid_fringe_gap_ms },
                "commands": [],
            }),
            calibration: vec![(MOCK_CALIBRATION_FILE.to_string(), calibration)],
            files: self.recording_files.clone(),
        })
    }
}

#[cfg(test)]
mod stream_lifecycle_tests {
    use super::*;

    #[tokio::test]
    async fn a_late_preview_stop_does_not_stop_the_capture_stream() {
        let transport = DeviceTransport::Virtual { name: "stream-lifecycle".into() };
        let mut device = MockDevice::new(transport);
        let _preview = device.start_preview().await.unwrap();
        let mut frames = device.start_scan(&ScanConfig::default()).await.unwrap();
        device.stop_preview().await.unwrap();
        // Generous limits: both waits return as soon as the frame or the close arrives, and a
        // loaded machine can take seconds for one render.
        let frame = tokio::time::timeout(Duration::from_secs(60), frames.recv()).await.unwrap();
        assert!(frame.is_some(), "a late preview stop must leave the capture stream open");
        device.stop_scan().await.unwrap();
        assert!(tokio::time::timeout(Duration::from_secs(60), frames.recv()).await.unwrap().is_none());
    }
}

#[cfg(test)]
mod intrinsics_tests {
    use super::*;

    #[test]
    fn synthetic_depth_back_projects_to_multi_object_scene() {
        let frame = MockDevice::render_synthetic_frame(640, 512, 0.0, 0);
        let cloud = frame.depth.to_point_cloud(150.0, 420.0);
        assert!(cloud.len() > 20_000, "dense scene points, got {}", cloud.len());

        // Transform sensor-frame points into world coordinates and verify each object exists.
        let mut turntable_pts = 0usize;
        let mut vase_pts = 0usize;
        let mut canister_pts = 0usize;
        let mut block_pts = 0usize;
        for p in &cloud.points {
            let w = frame.sensor_pose.transform_point3(Vec3::from(p.position));
            if w.z.abs() < 1.5 && (w.x * w.x + w.y * w.y).sqrt() <= 106.0 {
                turntable_pts += 1;
            }
            if w.z > 80.0 && w.z <= 116.0 && (w.x * w.x + w.y * w.y).sqrt() < 47.0 {
                vase_pts += 1;
            }
            if w.z > 5.0 && w.z <= 77.0 && ((w.x - 66.0).hypot(w.y - 14.0) < 22.5) {
                canister_pts += 1;
            }
            if w.z > 5.0 && w.z <= 49.0 && ((w.x + 62.0).hypot(w.y + 14.0) < 25.0) {
                block_pts += 1;
            }
        }
        assert!(turntable_pts > 5_000, "turntable_pts={turntable_pts}");
        assert!(vase_pts > 500, "vase_pts={vase_pts}");
        assert!(canister_pts > 500, "canister_pts={canister_pts}");
        assert!(block_pts > 500, "block_pts={block_pts}");
    }

    #[test]
    fn synthetic_color_projects_distinct_objects_and_backdrop() {
        let frame = MockDevice::render_synthetic_frame(640, 512, 0.0, 100);
        let cam = frame.color.camera.as_ref().expect("calibrated ColorCamera");
        assert_eq!((frame.color.image.width, frame.color.image.height, frame.color.image.channels), (640, 512, 3));

        // Top-left corner pixel belongs to cool backdrop (B > R).
        let img = &frame.color.image.data;
        assert!(img[2] > img[0], "corner backdrop should be cool: R={}, B={}", img[0], img[2]);

        let sample_world = |world: Vec3| -> [u8; 3] {
            let sensor = frame.sensor_pose.inverse().transform_point3(world);
            let (px, _) = cam.project_sensor(sensor).expect("in color view");
            let x = (px.x.round() as u32).min(639);
            let y = (px.y.round() as u32).min(511);
            let off = ((y * 640 + x) * 3) as usize;
            [img[off], img[off + 1], img[off + 2]]
        };

        // Terracotta vase center front face -> R > B and R > G.
        let vase_rgb = sample_world(Vec3::new(0.0, -30.0, 55.0));
        assert!(vase_rgb[0] > vase_rgb[1] && vase_rgb[0] > vase_rgb[2], "vase_rgb={vase_rgb:?}");

        // Cobalt canister front face -> B > R and B > G.
        let can_rgb = sample_world(Vec3::new(66.0, -7.0, 40.0));
        assert!(can_rgb[2] > can_rgb[0] && can_rgb[2] > can_rgb[1], "can_rgb={can_rgb:?}");

        // Sage-green block top/front face -> G > R and G > B.
        let blk_rgb = sample_world(Vec3::new(-62.0, -14.0, 48.0));
        assert!(blk_rgb[1] > blk_rgb[0] && blk_rgb[1] > blk_rgb[2], "blk_rgb={blk_rgb:?}");
    }
}

#[cfg(test)]
mod mode_table_tests {
    use super::*;
    use crate::modes::{Availability, LightSource};

    /// The app's `--mock-modes pop4` gives the simulator another device's table; the device must
    /// then agree with that table when a scan starts (it used to report the modes but refuse to
    /// start them, so a development scan failed with "not available on this device").
    #[tokio::test]
    async fn another_mode_table_is_reported_and_startable() {
        let transport = DeviceTransport::Virtual { name: "mock-modes".into() };
        let mut modes = MockDevice::new(transport.clone()).capabilities().modes.clone();
        modes.light_sources.push((LightSource::VcselRapid, Availability::Available));
        let config = ScanConfig { light: LightSource::VcselRapid, ..ScanConfig::default() };

        let mut honest = MockDevice::new(transport.clone());
        assert!(honest.start_scan(&config).await.is_err(), "the honest simulator has no VCSEL mode");

        let mut device = MockDevice::new(transport).with_mode_support(modes);
        assert!(device.capabilities().modes.can_scan(config.light, config.tracking, config.object));
        let mut frames = device.start_scan(&config).await.expect("the reported mode table promises this mode");
        assert!(frames.recv().await.is_some(), "an overridden mode still streams frames");
        device.stop_scan().await.unwrap();
    }

    /// A mode listed in `color_off` is answered as colourless before the start, and its stream
    /// then carries no colour, though colour was asked for: the answer and the stream agree.
    #[tokio::test]
    async fn a_mode_listed_without_colour_streams_none_and_says_why() {
        use crate::modes::TrackingMode;
        let transport = DeviceTransport::Virtual { name: "colour-off".into() };
        let config = ScanConfig { color_texture: true, ..ScanConfig::default() };
        let plain = MockDevice::new(transport.clone());
        assert_eq!(plain.capabilities().scan_color_refusal(&config), None);
        assert_eq!(
            plain.capabilities().scan_color_refusal(&ScanConfig { color_texture: false, ..config.clone() }).as_deref(),
            Some("colour is off for this scan")
        );
        let no_rgb = ScannerCapabilities::default();
        assert_eq!(no_rgb.scan_color_refusal(&config).as_deref(), Some("this scanner has no colour camera"));

        let mut device = MockDevice::new(transport).with_color_off(LightSource::FullFieldHd, TrackingMode::Feature, "Full-field HD over this link sends no colour");
        assert_eq!(device.capabilities().scan_color_refusal(&config).as_deref(), Some("Full-field HD over this link sends no colour"));
        // Other pairs are not affected.
        assert_eq!(device.capabilities().color_off_reason(LightSource::FullFieldHd, TrackingMode::Marker), None);
        let mut frames = device.start_scan(&config).await.unwrap();
        for _ in 0..3 {
            let f = frames.recv().await.expect("frames");
            assert!(f.depth.is_some() && f.color.is_none(), "frame {} carries colour", f.frame_index);
        }
        device.stop_scan().await.unwrap();
    }
}

#[cfg(test)]
mod progress_tests {
    use super::*;
    use crate::events::{ProgressSink, StartStage};

    fn collector() -> (ProgressSink, Arc<std::sync::Mutex<Vec<StartStage>>>) {
        let seen = Arc::new(std::sync::Mutex::new(Vec::new()));
        let s = seen.clone();
        (Arc::new(move |stage: &StartStage| s.lock().unwrap().push(stage.clone())), seen)
    }

    /// The simulator reports a connect's and a start's stages in a real scanner's order, ending in
    /// `Connected` / `Ready`, and a start while it streams begins by stopping that stream.
    #[tokio::test]
    async fn the_simulator_reports_connect_and_start_stages_in_order() {
        let (sink, seen) = collector();
        let transport = DeviceTransport::Virtual { name: "progress".into() };
        let mut device = MockDriver::new().connect_with_progress(&transport, Some(sink)).await.unwrap();
        assert_eq!(*seen.lock().unwrap(), vec![StartStage::Connecting { link: "a simulated link".into() }, StartStage::Connected]);
        seen.lock().unwrap().clear();

        let config = ScanConfig::default();
        let mut frames = device.start_scan(&config).await.unwrap();
        let mode = config.light.label().to_string();
        let first = vec![
            StartStage::SwitchingMode { mode: mode.clone(), reload: false },
            StartStage::OpeningStream,
            StartStage::WaitingForFirstFrame,
            StartStage::Ready,
        ];
        assert_eq!(*seen.lock().unwrap(), first);
        assert!(frames.recv().await.is_some());
        seen.lock().unwrap().clear();

        let _again = device.start_scan(&config).await.unwrap();
        let stages = seen.lock().unwrap().clone();
        assert_eq!(stages.first(), Some(&StartStage::StoppingPreviousStream), "{stages:?}");
        assert_eq!(stages.last(), Some(&StartStage::Ready));
        seen.lock().unwrap().clear();
        device.stop_scan().await.unwrap();
        assert_eq!(*seen.lock().unwrap(), vec![StartStage::Stopping, StartStage::Stopped]);

        // `None` stops the reporting.
        device.set_progress(None);
        seen.lock().unwrap().clear();
        let _frames = device.start_scan(&config).await.unwrap();
        assert!(seen.lock().unwrap().is_empty());
        device.stop_scan().await.unwrap();
    }

    #[test]
    fn a_dark_platter_gives_depth_on_its_stickers_only_and_still_things_do_not_turn() {
        let config = ScanConfig { turntable_mode: crate::types::TurntableMode::TurntableContinuous, ..Default::default() };
        let plain = MockMotion { turntable_step_rad: 10f32.to_radians(), ..Default::default() };
        let dark = MockMotion { dark_platter: true, still_things: MOCK_STILL_THINGS, ..plain };
        let frame = |m: &MockMotion, i: u64| MockDevice::scan_frame(&config, m, i).depth.unwrap();
        // What each pixel with depth shows, by the truth.
        let seen = |i: u64| {
            let (rig, scene, _) = MockDevice::scan_view(&config, &dark, i);
            let depth = frame(&dark, i);
            let hits = (0..rig.height).flat_map(|y| (0..rig.width).map(move |x| (x, y)));
            hits.filter_map(|(x, y)| {
                let hit = trace_scene_at(rig.sensor_pose.translation, rig.ray_dir(x, y), &scene)?;
                Some((hit, depth.data[(y * rig.width + x) as usize] > 0, scene))
            })
            .collect::<Vec<_>>()
        };
        let (first, later) = (seen(1), seen(4));
        let platter: Vec<_> = first.iter().filter(|(h, ..)| h.material == SceneMaterial::Turntable).collect();
        let with_depth = platter.iter().filter(|(_, d, _)| *d).count();
        assert!(with_depth > 100 && with_depth * 20 < platter.len(), "{with_depth} of {} platter pixels", platter.len());
        assert!(platter.iter().all(|(h, d, scene)| *d == (sticker_at(h, scene) == 1)));
        assert!(first.iter().all(|(h, d, _)| *d || h.material == SceneMaterial::Turntable), "everything else gives depth");
        assert!(!first.iter().any(|(h, ..)| matches!(h.material, SceneMaterial::Table | SceneMaterial::MarkedTable)));
        // Each of the things is seen, further out than the platter, and where it was after 30 degrees.
        let still = |all: &[(RayHit, bool, SceneState)]| all.iter().filter(|(h, ..)| h.material == SceneMaterial::Clutter).map(|(h, ..)| h.pos).collect::<Vec<_>>();
        let (a, b) = (still(&first), still(&later));
        assert!(a.iter().all(|p| p.truncate().length() > 118.0));
        for thing in MOCK_STILL_THINGS {
            let centre = match *thing { StillThing::Block { centre, .. } => Vec3::from(centre), StillThing::Post { at, z, .. } => Vec3::new(at[0], at[1], 0.5 * (z[0] + z[1])) };
            for all in [&a, &b] {
                assert!(all.iter().filter(|p| p.distance(centre) < 95.0).count() > 60, "{thing:?}");
            }
        }
        // Another seed is another run of the noise only.
        let noisy = |noise_seed: u64| frame(&MockMotion { depth_noise_mm: 0.2, noise_seed, ..dark }, 2);
        assert_eq!(noisy(0).data, noisy(0).data);
        assert_ne!(noisy(0).data, noisy(1).data);
        assert!(noisy(0).data.iter().zip(&noisy(1).data).all(|(a, b)| a.abs_diff(*b) < 20));
    }

    /// The simulator has no buttons: no key channel.
    #[test]
    fn the_simulator_reports_no_keys() {
        let device = MockDevice::new(DeviceTransport::Virtual { name: "keys".into() });
        assert!(device.key_events().is_none());
        // Tests can give it buttons.
        let (device, keys) = MockDevice::new(DeviceTransport::Virtual { name: "keys".into() }).with_keys();
        let mut rx = device.key_events().expect("key channel");
        let key = crate::events::ScannerKey { code: 0x72, raw: [0x72, 0, 0, 0, 0, 0, 0, 0], device_ms: 1 };
        keys.send(key).unwrap();
        assert_eq!(rx.try_recv().unwrap(), key);
    }
}

#[cfg(test)]
mod recording_tests {
    use super::*;
    use crate::modes::TrackingMode;
    use crate::types::TurntableMode;

    #[test]
    fn a_logged_colour_pairing_decides_which_colour_frame_a_replay_gives() {
        use crate::ColorPick;
        let config = ScanConfig { color_texture: true, ..ScanConfig::default() };
        let motion = MockMotion::default();
        let frames: Vec<_> = (1..=3).map(|i| MockDevice::scan_frame(&config, &motion, i)).collect();
        let main: Vec<u8> = frames.iter().flat_map(encode_main_record).collect();
        let rgb: Vec<u8> = frames.iter().flat_map(|f| encode_rgb_record(f.color.as_ref().unwrap())).collect();
        let cal = serde_json::to_vec(&MockDevice::calibration()).unwrap();
        let t = |i: usize| frames[i].timestamp_ms;
        let run = |pairing: &dyn Fn(u64) -> ColorPick| {
            let mut got = Vec::new();
            decode_recording_paired(&cal, &main, Some(&rgb), pairing, |f| {
                got.push(f.color.map(|c| c.timestamp_ms));
                true
            })
            .unwrap();
            got
        };
        assert_eq!(run(&|_| ColorPick::Rule), [Some(t(0)), Some(t(1)), Some(t(2))], "no log: the same time stamp");
        let logged = |ts: u64| if ts == t(0) { ColorPick::NoColor } else if ts == t(1) { ColorPick::Frame(t(0)) } else { ColorPick::Rule };
        assert_eq!(run(&logged), [None, Some(t(0)), Some(t(2))], "none, an older colour frame, the rule");
    }

    #[test]
    fn a_compressed_recording_decodes_like_a_plain_one() {
        use crate::recording::{wait_finished, RawRecorder, RecordStats};
        let config = ScanConfig { color_texture: true, ..ScanConfig::default() };
        let motion = MockMotion::default();
        let frames: Vec<_> = (1..=4).map(|i| MockDevice::scan_frame(&config, &motion, i)).collect();
        let cal = serde_json::to_vec(&MockDevice::calibration()).unwrap();
        let dir = std::env::temp_dir().join(format!("scancraft-mock-rec-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let (main_path, rgb_path) = (dir.join("raw.bin"), dir.join("raw_rgb.bin"));
        let (ms, rs) = (RecordStats::new(), RecordStats::new());
        let (m, r) = (RawRecorder::open(&main_path, false, ms.clone(), 64 << 20).unwrap(), RawRecorder::open(&rgb_path, false, rs.clone(), 64 << 20).unwrap());
        for f in &frames {
            m.push(encode_main_record(f));
            r.push(encode_rgb_record(f.color.as_ref().unwrap()));
        }
        drop((m, r));
        assert!(wait_finished(&[ms.clone(), rs.clone()], std::time::Duration::from_secs(30)));
        let (main, rgb) = (std::fs::read(&main_path).unwrap(), std::fs::read(&rgb_path).unwrap());
        assert_eq!(&main[..8], &crate::recording::container::MAGIC, "the simulator's recording is the compressed form");
        let plain_main: Vec<u8> = frames.iter().flat_map(encode_main_record).collect();
        let plain_rgb: Vec<u8> = frames.iter().flat_map(|f| encode_rgb_record(f.color.as_ref().unwrap())).collect();
        let run = |main: &[u8], rgb: &[u8]| {
            let mut got = Vec::new();
            decode_recording(&cal, main, Some(rgb), |f| {
                got.push((f.frame_index, f.depth.map(|d| d.data), f.color.map(|c| c.image.data)));
                true
            })
            .unwrap();
            got
        };
        let (packed, plain) = (run(&main, &rgb), run(&plain_main, &plain_rgb));
        assert_eq!(plain.len(), 4);
        assert!(packed == plain, "the same frames, bit for bit");
        assert!((main.len() as u64) < ms.snapshot().bytes_in.unwrap(), "the simulator's depth records compress");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_recorded_frame_decodes_to_the_frame_sent() {
        let config = ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, tracking: TrackingMode::Marker, color_texture: true, ..ScanConfig::default() };
        let motion = MockMotion::default();
        let frame = MockDevice::scan_frame(&config, &motion, 5);
        let mut main = encode_main_record(&frame);
        // A cut-off record at the end (the recording stopped mid-write) is ignored.
        let second = encode_main_record(&MockDevice::scan_frame(&config, &motion, 6));
        main.extend_from_slice(&second[..second.len() / 2]);
        let rgb = encode_rgb_record(frame.color.as_ref().unwrap());
        let cal = serde_json::to_vec(&MockDevice::calibration()).unwrap();
        let mut got = Vec::new();
        let n = decode_recording(&cal, &main, Some(&rgb), |f| {
            got.push(f);
            true
        })
        .unwrap();
        assert_eq!(n, 1);
        let g = &got[0];
        assert_eq!((g.frame_index, g.timestamp_ms), (5, 5 * motion.period_ms));
        assert_eq!(g.depth.as_ref().unwrap().data, frame.depth.as_ref().unwrap().data);
        assert_eq!(g.depth.as_ref().unwrap().intrinsics, frame.depth.as_ref().unwrap().intrinsics);
        let (gi, fi) = (g.ir.as_ref().unwrap(), frame.ir.as_ref().unwrap());
        assert_eq!(gi.left.data, fi.left.data);
        assert_eq!(gi.right.as_ref().unwrap().data, fi.right.as_ref().unwrap().data, "the right IR image of a marker pass");
        assert_eq!(gi.rig, fi.rig);
        assert_eq!(g.imu.unwrap().orientation, frame.imu.unwrap().orientation);
        assert_eq!(g.color.as_ref().unwrap().image.data, frame.color.as_ref().unwrap().image.data);
    }

    #[test]
    fn the_turntable_turns_under_a_fixed_scanner_and_the_imu_stands_still() {
        let config = ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, ..ScanConfig::default() };
        let motion = MockMotion::default();
        let (a, b) = (MockDevice::scan_frame(&config, &motion, 1), MockDevice::scan_frame(&config, &motion, 31));
        assert_eq!(a.imu.unwrap().orientation, b.imu.unwrap().orientation, "the scanner does not move");
        assert_eq!(b.imu.unwrap().angular_velocity, Vec3::ZERO);
        // The static table stays where it was; the turntable top changed (it turned 36 degrees).
        let (da, db) = (&a.depth.as_ref().unwrap().data, &b.depth.as_ref().unwrap().data);
        let changed = da.iter().zip(db).filter(|(x, y)| x != y).count();
        assert!(changed > 2_000 && changed < da.len() / 2, "{changed} of {} pixels changed", da.len());
        // Ground truth: the sensor orbits the turntable by the turn, about the turntable axis.
        let (t1, t31) = (MockDevice::scan_truth(&config, &motion, 1), MockDevice::scan_truth(&config, &motion, 31));
        let turned = t1.rotation.angle_between(t31.rotation);
        assert!((turned - 30.0 * motion.turntable_step_rad).abs() < 1e-4, "{}", turned.to_degrees());
        assert!((t1.translation.length() - t31.translation.length()).abs() < 1e-3);
        // Marker stickers are bright in the IR image.
        let bright = a.ir.as_ref().unwrap().left.data.iter().filter(|&&v| v >= 240).count();
        assert!(bright > 100, "{bright} marker pixels");
        // Handheld passes orbit the static scene as before.
        let hand = MockDevice::scan_frame(&ScanConfig::default(), &motion, 31);
        assert!(hand.imu.unwrap().angular_velocity.z > 0.0);
        assert!(hand.ir.as_ref().unwrap().right.is_none(), "an IR pair only for marker tracking");
    }

    #[test]
    fn table_markers_stay_on_the_static_table_and_a_held_scanner_moves() {
        let config = ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, ..ScanConfig::default() };
        let plain = MockMotion::default();
        let marked = MockMotion { table_markers: MOCK_TABLE_MARKERS.len(), ..plain };
        let bright = |f: &SensorFrame| f.ir.as_ref().unwrap().left.data.iter().filter(|&&v| v >= 240).count();
        let (a, b) = (MockDevice::scan_frame(&config, &plain, 1), MockDevice::scan_frame(&config, &marked, 1));
        // Same depth (stickers are flat), more bright sticker pixels, all of them on the table.
        assert_eq!(a.depth.as_ref().unwrap().data, b.depth.as_ref().unwrap().data);
        assert!(bright(&b) > bright(&a) + 100, "{} vs {} sticker pixels", bright(&b), bright(&a));
        // The table stickers do not turn: 30 frames later the same table pixels are bright.
        let later = MockDevice::scan_frame(&config, &marked, 31);
        let objects = MockDevice::scan_object_image(&config, &marked, 1);
        let on_table = |f: &SensorFrame| {
            let ir = &f.ir.as_ref().unwrap().left;
            (0..ir.data.len()).filter(|&i| ir.data[i] >= 240 && objects.at(i as u32 % ir.width, i as u32 / ir.width) == Some(MockObject::Table)).collect::<Vec<_>>()
        };
        let (first, last) = (on_table(&b), on_table(&later));
        assert!(first.len() > 100, "{} table sticker pixels", first.len());
        let kept = first.iter().filter(|i| last.contains(i)).count();
        // (Some are hidden by the objects, which turned in front of them.)
        assert!(kept * 10 >= first.len() * 7, "{kept} of {} table sticker pixels stayed", first.len());
        // Off by default: the existing scenes are unchanged.
        assert_eq!(plain.table_markers, 0);
        assert!(plain.sway.is_none() && plain.turn_every == 0);
        // A held scanner moves and the IMU says so; the truth follows it.
        let held = MockMotion { sway: Some(MockSway::default()), ..plain };
        let (h1, h10) = (MockDevice::scan_frame(&config, &held, 1), MockDevice::scan_frame(&config, &held, 10));
        assert_ne!(h1.imu.unwrap().orientation, h10.imu.unwrap().orientation);
        let (t1, t10) = (MockDevice::scan_truth(&config, &held, 1), MockDevice::scan_truth(&config, &plain, 1));
        assert!(t1.translation.distance(t10.translation) < 1e-3, "the sway starts at the tripod view");
        // Turned in steps: still between the steps, then a jump.
        let steps = MockMotion { turn_every: 8, ..plain };
        let angle = |i| MockDevice::scan_truth(&config, &steps, i).rotation.angle_between(MockDevice::scan_truth(&config, &steps, 1).rotation).to_degrees();
        assert!(angle(8) < 1e-3 && (angle(9) - 8.0 * plain.turntable_step_rad.to_degrees()).abs() < 1e-3, "{} {}", angle(8), angle(9));
    }

    #[test]
    fn the_object_image_is_the_exact_silhouette_of_what_the_depth_sees() {
        let config = ScanConfig { color_texture: true, ..ScanConfig::default() };
        let motion = MockMotion::default();
        let frame = MockDevice::scan_frame(&config, &motion, 5);
        let img = MockDevice::scan_object_image(&config, &motion, 5);
        let depth = frame.depth.as_ref().unwrap();
        assert_eq!((img.width, img.height), (depth.width, depth.height));
        // The colour camera sits 12 mm beside the depth camera (about 28 px of parallax), so the
        // silhouettes are the colour camera's own.
        let count = |o: MockObject| img.mask_of(o, 0).iter().filter(|&&v| v > 0).count();
        for o in [MockObject::Vase, MockObject::Canister, MockObject::Block, MockObject::Turntable] {
            assert!(count(o) > 500, "{o:?}: {} px", count(o));
        }
        assert_eq!(count(MockObject::Table), 0, "the handheld scene has no static table");
        // Dilation grows a mask by the given pixels in every direction.
        let vase = img.mask_of(MockObject::Vase, 0);
        let grown = img.mask_of(MockObject::Vase, 3);
        assert!(grown.iter().zip(&vase).all(|(g, v)| *g >= *v));
        let (a, b) = (vase.iter().filter(|&&v| v > 0).count(), grown.iter().filter(|&&v| v > 0).count());
        assert!(b > a + 3 * 100, "{a} -> {b}");
        // The turntable scene has its table and wall.
        let turn = ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, color_texture: true, ..ScanConfig::default() };
        let t = MockDevice::scan_object_image(&turn, &motion, 1);
        assert!(t.mask_of(MockObject::Table, 0).iter().filter(|&&v| v > 0).count() > 10_000);
        // Frames later the vase moved with the turntable.
        let t31 = MockDevice::scan_object_image(&turn, &motion, 31);
        assert_ne!(t.mask_of(MockObject::Vase, 0), t31.mask_of(MockObject::Vase, 0));
    }
}

#[cfg(test)]
mod scene_hash_tests {
    //! Fingerprints of the default scenes' rendered bytes, pinned before the colour-geometry
    //! simulator options existed (2026-12-21, stage S0 of docs/reports/2026-12-21-colour-geometry-s1.md):
    //! every later change must reproduce them bit for bit when the new options are at their
    //! defaults. FNV-1a 64 over the depth, left-IR and colour bytes of each frame.
    use super::*;
    use crate::types::TurntableMode;

    fn fnv1a(bytes: &[u8]) -> u64 {
        let mut h = 0xcbf2_9ce4_8422_2325u64;
        for &b in bytes {
            h ^= b as u64;
            h = h.wrapping_mul(0x0000_0100_0000_01b3);
        }
        h
    }

    fn frame_hashes(config: &ScanConfig, motion: &MockMotion, frame_index: u64) -> (u64, u64, u64) {
        let frame = MockDevice::scan_frame(config, motion, frame_index);
        let depth = frame.depth.as_ref().map(|d| fnv1a(bytemuck_cast_u16(&d.data))).unwrap_or(0);
        let ir = frame.ir.as_ref().map(|i| fnv1a(&i.left.data)).unwrap_or(0);
        let color = frame.color.as_ref().map(|c| fnv1a(&c.image.data)).unwrap_or(0);
        (depth, ir, color)
    }

    fn bytemuck_cast_u16(data: &[u16]) -> &[u8] {
        // Little-endian bytes of the u16 samples, without a dependency.
        unsafe { std::slice::from_raw_parts(data.as_ptr() as *const u8, data.len() * 2) }
    }

    /// (depth, IR, colour) FNV-1a of frames 1, 50, 200, measured at HEAD 64f6b11 before any
    /// simulator change; the defaults of every later option must reproduce them.
    /// Measured on Linux: Windows' `sin` / `cos` round some samples differently, so the values
    /// hold there only (on Windows 64f6b11 and the later simulator agree with each other too).
    const TURNTABLE_HASHES: [[u64; 3]; 3] = [
        [0x38afe322e7e55539, 0x24384fc24559275c, 0x46a767b4316be5b7],
        [0x8812333e928fa7bf, 0x40b0af6d251c5007, 0xc13c93e0981f1b12],
        [0x19d425477d7a8859, 0x5ae337369f5cf8fa, 0x127f5104139c9b09],
    ];
    const HANDHELD_HASHES: [[u64; 3]; 3] = [
        [0xa66e4ac14c77fc87, 0x42bc62f1449cb530, 0x597697bf8e38fa5d],
        [0xb087965c6c1f0c4a, 0x93c9db97fb920639, 0x8f0ef94657e615c6],
        [0x9834eb16b541e7f4, 0x5e8c6c7509f918de, 0x24d292898b2a8e47],
    ];

    #[test]
    #[cfg_attr(not(target_os = "linux"), ignore = "the pinned bytes were measured on Linux")]
    fn default_scene_bytes_are_unchanged() {
        let motion = MockMotion::default();
        let turntable = ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, color_texture: true, ..ScanConfig::default() };
        let handheld = ScanConfig { color_texture: true, ..ScanConfig::default() };
        let mut turntable_got = [[0u64; 3]; 3];
        let mut handheld_got = [[0u64; 3]; 3];
        for (i, frame_index) in [1u64, 50, 200].into_iter().enumerate() {
            let got = frame_hashes(&turntable, &motion, frame_index);
            turntable_got[i] = [got.0, got.1, got.2];
            println!("turntable frame {frame_index}: {:016x} {:016x} {:016x}", got.0, got.1, got.2);
            let got = frame_hashes(&handheld, &motion, frame_index);
            handheld_got[i] = [got.0, got.1, got.2];
            println!("handheld frame {frame_index}: {:016x} {:016x} {:016x}", got.0, got.1, got.2);
        }
        for i in 0..3 {
            assert_eq!(turntable_got[i], TURNTABLE_HASHES[i], "turntable frame {}", [1u64, 50, 200][i]);
            assert_eq!(handheld_got[i], HANDHELD_HASHES[i], "handheld frame {}", [1u64, 50, 200][i]);
        }
    }
}

#[cfg(test)]
mod mode_hash_tests {
    //! Fingerprints of every mode's rendered bytes, pinned on 2026-12-29 on the code before the
    //! Hybrid HD projector existed (base 1e6d8602; goal c of
    //! `docs/reports/2026-12-29-simulator-hybrid.md`): that change must leave every other mode
    //! bit for bit as it was, and Hybrid HD's own depth map and colour pictures untouched (only
    //! its IR pictures gain the projected patterns). FNV-1a 64 over the depth, left/right IR,
    //! colour and dots bytes of frames 1-3 under the default motion. Measured on Linux: Windows'
    //! `sin` / `cos` round some samples differently, so the values hold there only.
    use super::*;
    use crate::modes::{LightSource, TrackingMode};
    use crate::types::TurntableMode;

    fn fnv1a(bytes: &[u8]) -> u64 {
        let mut h = 0xcbf2_9ce4_8422_2325u64;
        for &b in bytes {
            h ^= b as u64;
            h = h.wrapping_mul(0x0000_0100_0000_01b3);
        }
        h
    }

    fn u16_bytes(data: &[u16]) -> &[u8] {
        unsafe { std::slice::from_raw_parts(data.as_ptr() as *const u8, data.len() * 2) }
    }

    /// (depth, IR left, IR right, colour, dots) of frames 1, 2, 3 for the modes that must not change.
    const OTHER_MODES: &[(&str, [[u64; 5]; 3])] = &[
        ("ff-feature-hand", [
            [0xa66e4ac14c77fc87, 0x42bc62f1449cb530, 0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
            [0xe7dfaa5210d1a0f5, 0x751ab7b8e87c3c2b, 0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
            [0xe227a434e6922062, 0xa8c83f316104020a, 0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
        ]),
        ("ff-feature-hand-color", [
            [0xa66e4ac14c77fc87, 0x42bc62f1449cb530, 0x0000000000000000, 0x597697bf8e38fa5d, 0x0000000000000000],
            [0xe7dfaa5210d1a0f5, 0x751ab7b8e87c3c2b, 0x0000000000000000, 0x6bfa94614f4fd81e, 0x0000000000000000],
            [0xe227a434e6922062, 0xa8c83f316104020a, 0x0000000000000000, 0x16c4d2a85adf8b2e, 0x0000000000000000],
        ]),
        ("ff-feature-tt", [
            [0x38afe322e7e55539, 0x24384fc24559275c, 0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
            [0x28c869bed610cdef, 0x94048e54eef09c08, 0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
            [0x5e3f5099c9ee0533, 0x3f6ab1ab3334b979, 0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
        ]),
        ("ff-marker-tt", [
            [0x38afe322e7e55539, 0x24384fc24559275c, 0xe9d1581dc60a1d5d, 0x0000000000000000, 0x0000000000000000],
            [0x28c869bed610cdef, 0x94048e54eef09c08, 0x9544040fb350d747, 0x0000000000000000, 0x0000000000000000],
            [0x5e3f5099c9ee0533, 0x3f6ab1ab3334b979, 0x70f887c4c832f69f, 0x0000000000000000, 0x0000000000000000],
        ]),
        ("ff-color-tt", [
            [0x38afe322e7e55539, 0x24384fc24559275c, 0x0000000000000000, 0x46a767b4316be5b7, 0x0000000000000000],
            [0x28c869bed610cdef, 0x94048e54eef09c08, 0x0000000000000000, 0xd85c3c961f1e8d3e, 0x0000000000000000],
            [0x5e3f5099c9ee0533, 0x3f6ab1ab3334b979, 0x0000000000000000, 0x67c6005f1888dd0b, 0x0000000000000000],
        ]),
        ("vcsel-feature-hand", [
            [0xa66e4ac14c77fc87, 0x42bc62f1449cb530, 0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
            [0xe7dfaa5210d1a0f5, 0x751ab7b8e87c3c2b, 0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
            [0xe227a434e6922062, 0xa8c83f316104020a, 0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
        ]),
        ("cross-color-hand", [
            [0xa66e4ac14c77fc87, 0x42bc62f1449cb530, 0x4b49640fb2401cb4, 0x597697bf8e38fa5d, 0x42bc62f1449cb530],
            [0xe7dfaa5210d1a0f5, 0x751ab7b8e87c3c2b, 0xe7e96286fa7c0f72, 0x6bfa94614f4fd81e, 0x751ab7b8e87c3c2b],
            [0xe227a434e6922062, 0xa8c83f316104020a, 0x205111a4ead1e7b5, 0x16c4d2a85adf8b2e, 0xa8c83f316104020a],
        ]),
        ("cross-feature-hand", [
            [0xa66e4ac14c77fc87, 0x42bc62f1449cb530, 0x4b49640fb2401cb4, 0x0000000000000000, 0x42bc62f1449cb530],
            [0xe7dfaa5210d1a0f5, 0x751ab7b8e87c3c2b, 0xe7e96286fa7c0f72, 0x0000000000000000, 0x751ab7b8e87c3c2b],
            [0xe227a434e6922062, 0xa8c83f316104020a, 0x205111a4ead1e7b5, 0x0000000000000000, 0xa8c83f316104020a],
        ]),
        ("cross-marker-tt", [
            [0x38afe322e7e55539, 0x24384fc24559275c, 0xe9d1581dc60a1d5d, 0x0000000000000000, 0x0000000000000000],
            [0x28c869bed610cdef, 0x94048e54eef09c08, 0x9544040fb350d747, 0x0000000000000000, 0x0000000000000000],
            [0x5e3f5099c9ee0533, 0x3f6ab1ab3334b979, 0x70f887c4c832f69f, 0x0000000000000000, 0x0000000000000000],
        ]),
        ("single-marker-hand", [
            [0xa66e4ac14c77fc87, 0x42bc62f1449cb530, 0x4b49640fb2401cb4, 0x0000000000000000, 0x0000000000000000],
            [0xe7dfaa5210d1a0f5, 0x751ab7b8e87c3c2b, 0xe7e96286fa7c0f72, 0x0000000000000000, 0x0000000000000000],
            [0xe227a434e6922062, 0xa8c83f316104020a, 0x205111a4ead1e7b5, 0x0000000000000000, 0x0000000000000000],
        ]),
    ];

    /// (depth, colour) of frames 1, 2, 3 for Hybrid HD: the projector must not disturb them.
    const HYBRID_UNCHANGED: &[(&str, [[u64; 2]; 3])] = &[
        ("hybrid-feature-hand", [
            [0xa66e4ac14c77fc87, 0x0000000000000000],
            [0xe7dfaa5210d1a0f5, 0x0000000000000000],
            [0xe227a434e6922062, 0x0000000000000000],
        ]),
        ("hybrid-feature-tt", [
            [0x38afe322e7e55539, 0x0000000000000000],
            [0x28c869bed610cdef, 0x0000000000000000],
            [0x5e3f5099c9ee0533, 0x0000000000000000],
        ]),
        ("hybrid-color-tt", [
            [0x38afe322e7e55539, 0x46a767b4316be5b7],
            [0x28c869bed610cdef, 0xd85c3c961f1e8d3e],
            [0x5e3f5099c9ee0533, 0x67c6005f1888dd0b],
        ]),
    ];

    fn modes() -> Vec<(&'static str, ScanConfig)> {
        let turntable = TurntableMode::TurntableContinuous;
        vec![
            ("ff-feature-hand", ScanConfig { light: LightSource::FullFieldHd, tracking: TrackingMode::Feature, ..Default::default() }),
            ("ff-feature-hand-color", ScanConfig { light: LightSource::FullFieldHd, tracking: TrackingMode::Feature, color_texture: true, ..Default::default() }),
            ("ff-feature-tt", ScanConfig { light: LightSource::FullFieldHd, tracking: TrackingMode::Feature, turntable_mode: turntable, ..Default::default() }),
            ("ff-marker-tt", ScanConfig { light: LightSource::FullFieldHd, tracking: TrackingMode::Marker, turntable_mode: turntable, ..Default::default() }),
            ("ff-color-tt", ScanConfig { light: LightSource::FullFieldHd, tracking: TrackingMode::Color, turntable_mode: turntable, ..Default::default() }),
            ("vcsel-feature-hand", ScanConfig { light: LightSource::VcselRapid, tracking: TrackingMode::Feature, ..Default::default() }),
            ("cross-color-hand", ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Color, ..Default::default() }),
            ("cross-feature-hand", ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Feature, ..Default::default() }),
            ("cross-marker-tt", ScanConfig { light: LightSource::CrossLines, tracking: TrackingMode::Marker, turntable_mode: turntable, ..Default::default() }),
            ("single-marker-hand", ScanConfig { light: LightSource::SingleLine, tracking: TrackingMode::Marker, ..Default::default() }),
            ("hybrid-feature-hand", ScanConfig { light: LightSource::HybridHd, tracking: TrackingMode::Feature, ..Default::default() }),
            ("hybrid-feature-tt", ScanConfig { light: LightSource::HybridHd, tracking: TrackingMode::Feature, turntable_mode: turntable, ..Default::default() }),
            ("hybrid-color-tt", ScanConfig { light: LightSource::HybridHd, tracking: TrackingMode::Color, turntable_mode: turntable, ..Default::default() }),
        ]
    }

    #[test]
    #[cfg_attr(not(target_os = "linux"), ignore = "the pinned bytes were measured on Linux")]
    fn every_other_mode_sends_the_same_bytes_as_before_the_hybrid_projector() {
        let motion = MockMotion::default();
        for (name, config) in modes() {
            for (i, frame_index) in [1u64, 2, 3].into_iter().enumerate() {
                let f = MockDevice::scan_frame(&config, &motion, frame_index);
                let depth = f.depth.as_ref().map(|d| fnv1a(u16_bytes(&d.data))).unwrap_or(0);
                let ir_l = f.ir.as_ref().map(|i| fnv1a(&i.left.data)).unwrap_or(0);
                let ir_r = f.ir.as_ref().and_then(|i| i.right.as_ref()).map(|r| fnv1a(&r.data)).unwrap_or(0);
                let color = f.color.as_ref().map(|c| fnv1a(&c.image.data)).unwrap_or(0);
                let dots = f.dots.as_ref().map(|i| fnv1a(&i.left.data)).unwrap_or(0);
                if let Some((_, want)) = OTHER_MODES.iter().find(|(n, _)| *n == name) {
                    assert_eq!([depth, ir_l, ir_r, color, dots], want[i], "{name} frame {frame_index}");
                } else {
                    let (_, want) = HYBRID_UNCHANGED.iter().find(|(n, _)| *n == name).expect("every mode is pinned");
                    assert_eq!([depth, color], want[i], "{name} frame {frame_index} (depth, colour)");
                }
            }
        }
    }
}

#[cfg(test)]
mod colour_geometry_scene_tests {
    //! Tests for the simulator options the colour-geometry scenes use (`MockMotion`'s
    //! `vase_offset_mm`, `static_clutter`, `turn_profile`, `spin_cue_only_on_object`).
    use super::*;
    use crate::modes::TrackingMode;
    use crate::TurntableMode;

    fn turntable_config() -> ScanConfig {
        ScanConfig {
            turntable_mode: TurntableMode::TurntableContinuous,
            tracking: TrackingMode::Color,
            color_texture: true,
            ..ScanConfig::default()
        }
    }

    /// Centroid (px) of the pixels that see `object` in an object image.
    fn centroid(img: &ObjectImage, object: MockObject) -> Option<(f32, f32)> {
        let (mut sx, mut sy, mut n) = (0.0f64, 0.0f64, 0u64);
        for y in 0..img.height {
            for x in 0..img.width {
                if img.at(x, y) == Some(object) {
                    sx += x as f64;
                    sy += y as f64;
                    n += 1;
                }
            }
        }
        (n > 0).then_some(((sx / n as f64) as f32, (sy / n as f64) as f32))
    }

    #[test]
    fn vase_offset_swings_the_silhouette_as_the_turntable_turns() {
        let config = turntable_config();
        let motion = MockMotion {
            smooth_textured_vase: true,
            vase_offset_mm: [40.0, 0.0],
            turntable_step_rad: 1.5f32.to_radians(),
            ..MockMotion::default()
        };
        let a = centroid(&MockDevice::scan_object_image(&config, &motion, 1), MockObject::Vase).expect("vase visible at frame 1");
        let b = centroid(&MockDevice::scan_object_image(&config, &motion, 60), MockObject::Vase).expect("vase visible at frame 60");
        let moved = ((a.0 - b.0).powi(2) + (a.1 - b.1).powi(2)).sqrt();
        println!("offset vase: silhouette centroid moved {moved:.1} px between frames 1 and 60");
        assert!(moved > 10.0, "the offset vase must swing across the image as it turns (moved {moved:.1} px)");
        // A centred rotationally symmetric vase stays put: the offset is what moves it.
        let centred = MockMotion { smooth_textured_vase: true, turntable_step_rad: 1.5f32.to_radians(), ..MockMotion::default() };
        let c0 = centroid(&MockDevice::scan_object_image(&config, &centred, 1), MockObject::Vase).unwrap();
        let c1 = centroid(&MockDevice::scan_object_image(&config, &centred, 60), MockObject::Vase).unwrap();
        let still = ((c0.0 - c1.0).powi(2) + (c0.1 - c1.1).powi(2)).sqrt();
        println!("centred vase: silhouette centroid moved {still:.1} px");
        assert!(still < 2.0, "a centred rotationally symmetric vase must not swing ({still:.1} px)");
    }

    #[test]
    fn static_clutter_is_fixed_in_the_world_while_the_turntable_turns() {
        let base = SceneState { static_table: true, static_clutter: true, view_yaw: 0.0, ..SceneState::default() };
        let scene0 = SceneState { angle: 0.0, ..base };
        let scene40 = SceneState { angle: 40.0f32.to_radians(), ..base };
        let rig = CameraRig::looking(640, 512, 0.0, TURNTABLE_ELEVATION_DEG, TURNTABLE_DISTANCE_MM);
        let orig = rig.sensor_pose.translation;
        let mut clutter = 0usize;
        for y in 0..rig.height {
            for x in 0..rig.width {
                let dir = rig.ray_dir(x, y);
                let (h0, h40) = (trace_scene_at(orig, dir, &scene0), trace_scene_at(orig, dir, &scene40));
                if let (Some(a), Some(b)) = (h0, h40) {
                    if a.material == SceneMaterial::Clutter && b.material == SceneMaterial::Clutter {
                        clutter += 1;
                        assert_eq!(a.pos, b.pos, "clutter world point moved with the turntable angle at ({x},{y})");
                        assert_eq!(a.t, b.t, "clutter depth changed with the turntable angle at ({x},{y})");
                        assert_eq!(
                            shade_rgb(Some(a), y, rig.height, &scene0),
                            shade_rgb(Some(b), y, rig.height, &scene40),
                            "clutter colour changed with the turntable angle at ({x},{y})"
                        );
                    }
                }
            }
        }
        println!("{clutter} pixels see the static clutter at both turntable angles");
        assert!(clutter > 200, "the static clutter must be clearly visible ({clutter} px)");
    }

    #[test]
    fn spin_cue_only_on_object_leaves_the_platter_bare() {
        let base = SceneState { static_table: true, spin_cue_only_on_object: true, ..SceneState::default() };
        let cued = SceneState { spin_cue_only_on_object: false, ..base };
        let rig = CameraRig::looking(640, 512, 0.0, TURNTABLE_ELEVATION_DEG, TURNTABLE_DISTANCE_MM);
        let orig = rig.sensor_pose.translation;
        let (mut stickers_cued, mut stickers_bare, mut ao_diff) = (0usize, 0usize, 0usize);
        for y in 0..rig.height {
            for x in 0..rig.width {
                let dir = rig.ray_dir(x, y);
                let hit = trace_scene_at(orig, dir, &base);
                if let Some(h) = hit {
                    if h.material == SceneMaterial::Turntable {
                        if sticker_at(&h, &base) != 0 {
                            stickers_bare += 1;
                        }
                        if sticker_at(&h, &cued) != 0 {
                            stickers_cued += 1;
                        }
                        if shade_rgb(Some(h), y, rig.height, &base) != shade_rgb(Some(h), y, rig.height, &cued) {
                            ao_diff += 1;
                        }
                    }
                }
            }
        }
        println!("platter pixels: stickers with cue {stickers_cued}, without {stickers_bare}, colour changed by the cue {ao_diff}");
        assert!(stickers_cued > 0, "the default platter carries marker stickers");
        assert_eq!(stickers_bare, 0, "with the spin cue only on the object the platter carries no stickers");
        assert!(ao_diff > 0, "dropping the canister/block blotches must change the platter's shading");
    }

    #[test]
    fn turned_angle_integrates_the_turn_profile() {
        let step = 0.5f32.to_radians();
        let m = |profile: TurnProfile| MockMotion { turntable_step_rad: step, turn_profile: profile, ..MockMotion::default() };
        // Constant: step x rate; `turn_every` keeps its meaning (a jump of `every` steps every
        // `every` frames, landing on the same cumulative angle as before).
        let c = m(TurnProfile::Constant);
        assert_eq!(turned_angle(&c, 0), 0.0);
        assert_eq!(turned_angle(&c, 7), 7.0 * step);
        let c5 = MockMotion { turn_every: 5, ..c };
        assert_eq!(turned_angle(&c5, 10), 10.0 * step);
        assert_eq!(turned_angle(&c5, 7), 5.0 * step);
        // StopGo: flat during the stops.
        let sg = m(TurnProfile::StopGo { run: 3, stop: 2 });
        assert_eq!(turned_angle(&sg, 3), 3.0 * step);
        assert_eq!(turned_angle(&sg, 5), 3.0 * step);
        assert_eq!(turned_angle(&sg, 6), 4.0 * step);
        // Uneven integrates the sine rate.
        let un = m(TurnProfile::Uneven { amp: 0.6, period_frames: 60.0 });
        let expected: f32 = (0..10).map(|i| 1.0 + 0.6 * (std::f32::consts::TAU * i as f32 / 60.0).sin()).sum();
        assert!((turned_angle(&un, 10) - expected * step).abs() < 1e-6, "uneven profile must integrate");
        // Reverse goes back after `at`.
        let rv = m(TurnProfile::Reverse { at: 4 });
        assert_eq!(turned_angle(&rv, 4), 4.0 * step);
        assert_eq!(turned_angle(&rv, 6), 2.0 * step);
        // Switch changes the profile mid-pass, the second re-indexed from 0.
        static BEFORE: TurnProfile = TurnProfile::Uneven { amp: 0.6, period_frames: 60.0 };
        static AFTER: TurnProfile = TurnProfile::StopGo { run: 90, stop: 30 };
        let sw = m(TurnProfile::Switch { at: 10, before: &BEFORE, after: &AFTER });
        assert_eq!(turned_angle(&sw, 10), turned_angle(&m(BEFORE), 10));
        assert_eq!(turned_angle(&sw, 12), turned_angle(&m(BEFORE), 10) + turned_angle(&m(AFTER), 2));
    }

    #[test]
    fn depth_noise_is_deterministic_and_zero_by_default() {
        let scene = SceneState::default();
        assert_eq!(depth_noise(&scene, 3, 4, 5), 0.0);
        let noisy = SceneState { depth_noise_mm: 0.8, ..SceneState::default() };
        let a = depth_noise(&noisy, 3, 4, 5);
        assert_eq!(a, depth_noise(&noisy, 3, 4, 5), "same pixel and frame give the same noise");
        assert_ne!(a, depth_noise(&noisy, 3, 4, 6), "the noise changes from frame to frame");
        assert_ne!(a, depth_noise(&noisy, 4, 4, 5), "the noise changes from pixel to pixel");
        // Roughly Gaussian: the mean over many samples is near 0 and the std near the amplitude.
        let samples: Vec<f32> = (0..2000u64).map(|i| depth_noise(&noisy, (i % 64) as u32, (i / 64) as u32, i)).collect();
        let mean = samples.iter().sum::<f32>() / samples.len() as f32;
        let std = (samples.iter().map(|s| (s - mean).powi(2)).sum::<f32>() / samples.len() as f32).sqrt();
        println!("depth noise: mean {mean:.3} mm, std {std:.3} mm (amplitude 0.8)");
        assert!(mean.abs() < 0.1 && (std - 0.8).abs() < 0.15, "noise must be zero-mean with the set amplitude");
    }
}

#[cfg(test)]
mod uneven_time_tests {
    use super::*;

    #[test]
    fn uneven_stamps_alternate_like_the_scanner_pairs() {
        let mut motion = MockMotion::default();
        motion.period_ms = 47;
        // Even cadence: one period a frame, as before.
        assert_eq!(frame_timestamp_ms(&motion, 1), 47);
        assert_eq!(frame_timestamp_ms(&motion, 4), 188);
        // Uneven: frame 1 carries the first gap, then the gaps alternate (even frame the first).
        motion.uneven_period_ms = Some((56, 255));
        let stamps: Vec<u64> = (1..=6).map(|i| frame_timestamp_ms(&motion, i)).collect();
        assert_eq!(stamps, [56, 112, 367, 423, 678, 734]);
        let gaps: Vec<u64> = stamps.windows(2).map(|w| w[1] - w[0]).collect();
        assert_eq!(gaps, [56, 255, 56, 255, 56]);
        // The frames a scan renders carry these stamps.
        let config = ScanConfig::default();
        for (i, want) in (1..=6u64).zip(stamps) {
            assert_eq!(MockDevice::scan_frame(&config, &motion, i).timestamp_ms, want, "frame {i}");
        }
    }

    #[test]
    fn recorded_frame_times_match_the_decoded_frames() {
        let config = ScanConfig::default();
        let mut motion = MockMotion::default();
        motion.uneven_period_ms = Some((56, 255));
        let cal = serde_json::to_vec(&MockDevice::calibration()).unwrap();
        let mut main = Vec::new();
        for i in 1..=8u64 {
            main.extend(encode_main_record(&MockDevice::scan_frame(&config, &motion, i)));
        }
        // A broken record (a payload shorter than its planes claim) is left out by both.
        let broken = encode_main_record(&MockDevice::scan_frame(&config, &motion, 9));
        main.extend(&broken[..broken.len() / 2]);
        let mut decoded = Vec::new();
        decode_recording_paired(&cal, &main, None, &|_| crate::ColorPick::Rule, |f| {
            decoded.push(f.timestamp_ms);
            true
        })
        .unwrap();
        assert_eq!(decoded.len(), 8, "the broken record is not decoded");
        assert_eq!(recorded_frame_times(&main).unwrap(), decoded, "the cheap read sees exactly the decoded frames");
        // A compressed recording reads the same (the container is unpacked first).
        let mut ctx = None;
        let enc = crate::recording::container::encode(main.clone(), true, &mut ctx);
        let mut packed = crate::recording::container::MAGIC.to_vec();
        packed.extend(enc.header());
        packed.extend(enc.payload);
        assert_eq!(recorded_frame_times(&packed).unwrap(), decoded);
    }
}

#[cfg(test)]
mod existing_picture_tests {
    use super::*;
    use crate::{TrackingMode, TurntableMode};

    // FNV-1a over the original renderer's samples, in frame and pixel order.
    fn feed(h: &mut u64, bytes: &[u8]) {
        for &b in bytes {
            *h = (*h ^ b as u64).wrapping_mul(0x100000001b3);
        }
    }

    #[test]
    fn existing_scene_pixels_survive_extra_print_options() {
        let mut sums = Vec::new();
        for scene in ["turntable", "handheld", "smooth", "box", "paper"] {
            let config = ScanConfig {
                tracking: TrackingMode::Marker,
                color_texture: true,
                turntable_mode: if matches!(scene, "handheld" | "paper") {
                    TurntableMode::HandheldFreeform
                } else {
                    TurntableMode::TurntableContinuous
                },
                ..ScanConfig::default()
            };
            let motion = MockMotion {
                smooth_textured_vase: matches!(scene, "smooth" | "box"),
                vase_box_mm: if scene == "box" { [35., 95.] } else { [0.; 2] },
                paper: if scene == "paper" { 57 } else { 0 },
                ..MockMotion::default()
            };
            let mut hashes = [0xcbf29ce484222325; 3];
            for i in [1, 13, 61] {
                let frame = MockDevice::scan_frame(&config, &motion, i);
                for z in frame.depth.unwrap().data {
                    feed(&mut hashes[0], &z.to_le_bytes());
                }
                let ir = frame.ir.unwrap();
                feed(&mut hashes[1], &ir.left.data);
                feed(&mut hashes[1], &ir.right.unwrap().data);
                feed(&mut hashes[2], &frame.color.unwrap().image.data);
            }
            sums.push(hashes);
        }
        assert_eq!(sums, [
            [7408147911374306340, 12849167505009602159, 13684991685434671837],
            [70014344171763130, 18373589593428628315, 15514648317916731004],
            [17548142429344930457, 12235953783229341198, 1436470400231967473],
            [16061017755250316021, 7361743656203223962, 16765251720473529333],
            [70014344171763130, 5374923897672767275, 7419671200547676188],
        ]);
    }
}
