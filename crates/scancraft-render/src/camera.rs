use glam::{Mat4, Vec2, Vec3};
use scancraft_core::BoundingBox;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CameraPreset {
    Front,
    Back,
    Top,
    Bottom,
    Right,
    Left,
    Isometric,
}

/// The part of the viewport the scene is meant to be seen in, in normalised device coordinates
/// (x right, y up, the whole viewport is -1..1 on both axes). Where cards cover the viewport's
/// sides the free part is narrower and off-centre: the orbit target is drawn at its centre and
/// the fit keeps the geometry inside it. The whole viewport is the default.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FreeView {
    pub centre: Vec2,
    pub half: Vec2,
}

impl Default for FreeView {
    fn default() -> Self {
        Self { centre: Vec2::ZERO, half: Vec2::ONE }
    }
}

#[derive(Debug, Clone)]
pub struct Camera {
    pub eye: Vec3,
    pub target: Vec3,
    pub up: Vec3,
    pub free: FreeView,
    pub aspect_ratio: f32,
    pub fov_y_rad: f32,
    pub z_near: f32,
    pub z_far: f32,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            // Default isometric CAD framing centered at origin (0, 0, 20mm)
            eye: Vec3::new(220.0, -340.0, 180.0),
            target: Vec3::new(0.0, 0.0, 20.0),
            up: Vec3::Z,
            free: FreeView::default(),
            aspect_ratio: 16.0 / 9.0,
            fov_y_rad: 45.0f32.to_radians(),
            z_near: 5.0,
            // Room scans are viewed from 10 m and more. The far plane costs no depth precision:
            // the near one decides that.
            z_far: 100_000.0,
        }
    }
}

impl Camera {
    pub fn view_matrix(&self) -> Mat4 {
        Mat4::look_at_rh(self.eye, self.target, self.up)
    }

    /// The perspective projection with the principal point moved to the centre of the free part
    /// of the viewport ([`FreeView`]): a point on the view axis (the orbit target) lands there.
    /// Everything that projects or unprojects (drawing, picking, the triad) goes through this.
    pub fn projection_matrix(&self) -> Mat4 {
        let mut m = Mat4::perspective_rh(self.fov_y_rad, self.aspect_ratio, self.z_near, self.z_far);
        // clip.w = -z_view, so adding -offset * z_view to clip.x / clip.y moves NDC by the offset.
        m.z_axis.x -= self.free.centre.x;
        m.z_axis.y -= self.free.centre.y;
        m
    }

    pub fn view_projection(&self) -> Mat4 {
        self.projection_matrix() * self.view_matrix()
    }

    /// Orbit the camera around the target point
    pub fn orbit(&mut self, delta_azimuth: f32, delta_elevation: f32) {
        let offset = self.eye - self.target;
        let radius = offset.length();
        if radius < 1e-4 {
            return;
        }

        let azimuth = offset.y.atan2(offset.x) + delta_azimuth;
        let mut elevation = (offset.z / radius).asin() + delta_elevation;

        let max_elev = 89.0f32.to_radians();
        elevation = elevation.clamp(-max_elev, max_elev);

        let cos_elev = elevation.cos();
        let new_offset = Vec3::new(
            radius * cos_elev * azimuth.cos(),
            radius * cos_elev * azimuth.sin(),
            radius * elevation.sin(),
        );

        self.eye = self.target + new_offset;
    }

    /// Pan the camera along its view plane
    pub fn pan(&mut self, delta_x: f32, delta_y: f32) {
        let forward = (self.target - self.eye).normalize();
        let right = forward.cross(self.up).normalize();
        let up = right.cross(forward).normalize();

        let delta = right * delta_x + up * delta_y;
        self.eye += delta;
        self.target += delta;
    }

    /// Zoom the camera towards the target point
    pub fn zoom(&mut self, factor: f32) {
        let offset = self.eye - self.target;
        let new_offset = offset * factor;
        if new_offset.length() > 20.0 && new_offset.length() < 50_000.0 {
            self.eye = self.target + new_offset;
        }
    }

    /// Set camera to a standard preset orientation while maintaining view distance
    pub fn set_view_preset(&mut self, preset: CameraPreset) {
        let dist = (self.eye - self.target).length().max(100.0);
        match preset {
            CameraPreset::Front => {
                self.eye = self.target + Vec3::new(0.0, -dist, 0.0);
                self.up = Vec3::Z;
            }
            CameraPreset::Back => {
                self.eye = self.target + Vec3::new(0.0, dist, 0.0);
                self.up = Vec3::Z;
            }
            CameraPreset::Top => {
                self.eye = self.target + Vec3::new(0.0, 0.0, dist);
                self.up = Vec3::Y;
            }
            CameraPreset::Bottom => {
                self.eye = self.target + Vec3::new(0.0, 0.0, -dist);
                self.up = Vec3::Y;
            }
            CameraPreset::Right => {
                self.eye = self.target + Vec3::new(dist, 0.0, 0.0);
                self.up = Vec3::Z;
            }
            CameraPreset::Left => {
                self.eye = self.target + Vec3::new(-dist, 0.0, 0.0);
                self.up = Vec3::Z;
            }
            CameraPreset::Isometric => {
                let norm = Vec3::new(1.0, -1.0, 1.0).normalize();
                self.eye = self.target + norm * dist;
                self.up = Vec3::Z;
            }
        }
    }

    /// Center view on bounding box and set comfortable distance
    pub fn fit_bounding_box(&mut self, bbox: &BoundingBox) {
        if bbox.is_empty() {
            return;
        }
        self.target = bbox.center();
        let radius = bbox.radius().max(20.0);
        // The bounding sphere fills about 80 % of the free part's smaller side (the whole view's
        // height unless cards cover its sides so far that the free part is narrower than tall).
        let tan_v = (self.fov_y_rad * 0.5).tan() * self.free.half.y.max(0.05);
        let tan_h = (self.fov_y_rad * 0.5).tan() * self.aspect_ratio * self.free.half.x.max(0.05);
        let dist = radius / tan_v.min(tan_h).atan().sin() * 1.25;
        let mut dir = self.eye - self.target;
        if dir.length_squared() < 1e-4 {
            dir = Vec3::new(0.0, -1.0, 0.4);
        }
        self.eye = self.target + dir.normalize() * dist;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_camera_projection() {
        let mut cam = Camera::default();
        let target_pt = cam.target;
        let view_pt = cam.view_matrix().transform_point3(target_pt);
        assert!(view_pt.z < -cam.z_near && view_pt.z > -cam.z_far, "view_pt.z was {}", view_pt.z);
        let ndc = cam.projection_matrix().project_point3(view_pt);
        assert!(ndc.x.abs() < 1e-4 && ndc.y.abs() < 1e-4, "NDC was {:?}", ndc);

        // Test with a bbox
        let bbox = BoundingBox::from_arrays([-50.0, -50.0, 200.0], [50.0, 50.0, 300.0]);
        cam.fit_bounding_box(&bbox);
        let view_center = cam.view_matrix().transform_point3(bbox.center());
        let ndc_center = cam.projection_matrix().project_point3(view_center);
        assert!(ndc_center.x.abs() < 1e-4 && ndc_center.y.abs() < 1e-4, "NDC center was {:?}", ndc_center);

        let corner = Vec3::new(40.0, 40.0, 290.0);
        let view_corner = cam.view_matrix().transform_point3(corner);
        assert!(view_corner.z < -cam.z_near && view_corner.z > -cam.z_far, "view_corner.z was {}", view_corner.z);
        let ndc_corner = cam.projection_matrix().project_point3(view_corner);
        assert!(ndc_corner.x.abs() <= 1.0 && ndc_corner.y.abs() <= 1.0, "NDC corner was {:?}", ndc_corner);
    }

    #[test]
    fn view_presets_place_eye_on_expected_axis() {
        let mut cam = Camera::default();
        let target = cam.target;

        cam.set_view_preset(CameraPreset::Top);
        assert!(cam.eye.z > target.z, "Top eye should be above target: {:?}", cam.eye);

        cam.set_view_preset(CameraPreset::Bottom);
        assert!(cam.eye.z < target.z, "Bottom eye should be below target: {:?}", cam.eye);

        cam.set_view_preset(CameraPreset::Front);
        assert!(cam.eye.y < target.y, "Front eye should be in front (-Y): {:?}", cam.eye);

        cam.set_view_preset(CameraPreset::Right);
        assert!(cam.eye.x > target.x, "Right eye should be +X: {:?}", cam.eye);

        cam.set_view_preset(CameraPreset::Left);
        assert!(cam.eye.x < target.x, "Left eye should be -X: {:?}", cam.eye);
    }

    #[test]
    fn top_and_bottom_presets_are_mirrored() {
        let mut cam = Camera::default();
        let target = cam.target;

        cam.set_view_preset(CameraPreset::Top);
        let top = cam.eye;
        cam.set_view_preset(CameraPreset::Bottom);
        let bottom = cam.eye;

        assert!((top.z - target.z) > 0.0);
        assert!((bottom.z - target.z) < 0.0);
        assert!(
            ((top.z - target.z) + (bottom.z - target.z)).abs() < 1e-3,
            "Top/Bottom should be equidistant: top={:?} bottom={:?}",
            top,
            bottom
        );
    }

    /// The principal point moves with the free part of the viewport: the target is drawn at its
    /// centre, the picking ray through that pixel passes the target, and the default is unchanged.
    #[test]
    fn free_view_moves_the_target_and_keeps_unprojection_exact() {
        let mut cam = Camera::default();
        let plain = cam.view_projection();
        cam.free = FreeView { centre: Vec2::new(0.4, -0.1), half: Vec2::new(0.6, 0.9) };
        let vp = cam.view_projection();
        let ndc = vp.project_point3(cam.target);
        assert!((ndc.x - 0.4).abs() < 1e-4 && (ndc.y + 0.1).abs() < 1e-4, "{ndc:?}");
        // Unprojecting that pixel at the target's depth gives the target back.
        let back = vp.inverse().project_point3(ndc);
        assert!(back.distance(cam.target) < 0.05, "{back:?} vs {:?}", cam.target);
        // A point to the right of the target stays to the right of the free centre.
        let right = cam.view_matrix().inverse().transform_vector3(Vec3::X);
        let off = vp.project_point3(cam.target + right * 30.0);
        assert!(off.x > ndc.x && (off.y - ndc.y).abs() < 1e-3, "{off:?}");
        // Default free view: identical to the plain projection.
        cam.free = FreeView::default();
        assert_eq!(cam.view_projection(), plain);
    }

    /// A room scan fits in the view, is not cut off behind, and can be zoomed.
    #[test]
    fn a_room_is_shown_whole_and_can_be_zoomed() {
        let mut cam = Camera::default();
        let bbox = BoundingBox::from_arrays([-5000.0, -4000.0, 0.0], [5000.0, 4000.0, 3000.0]);
        cam.fit_bounding_box(&bbox);
        let vp = cam.view_projection();
        for i in 0..8 {
            let corner = Vec3::new([-5000.0, 5000.0][i & 1], [-4000.0, 4000.0][i >> 1 & 1], [0.0, 3000.0][i >> 2]);
            let n = vp.project_point3(corner);
            assert!(n.abs().max_element() <= 1.0 && n.z >= 0.0, "{corner}: {n}");
        }
        let far = cam.eye.distance(cam.target);
        cam.zoom(0.9);
        assert!((cam.eye.distance(cam.target) / far - 0.9).abs() < 1e-3);
    }

    /// Fit keeps the geometry inside a free part that is narrower than tall.
    #[test]
    fn fit_keeps_the_geometry_inside_a_narrow_free_part() {
        let mut cam = Camera { aspect_ratio: 1.6, ..Camera::default() };
        cam.free = FreeView { centre: Vec2::new(0.5, 0.0), half: Vec2::new(0.4, 1.0) };
        let bbox = BoundingBox::from_arrays([-50.0, -50.0, -50.0], [50.0, 50.0, 50.0]);
        cam.fit_bounding_box(&bbox);
        let vp = cam.view_projection();
        for x in [-50.0, 50.0] {
            for y in [-50.0, 50.0] {
                for z in [-50.0, 50.0] {
                    let n = vp.project_point3(Vec3::new(x, y, z));
                    assert!(n.x >= 0.5 - 0.4 - 1e-3 && n.x <= 0.5 + 0.4 + 1e-3 && n.y.abs() <= 1.0, "{n:?}");
                }
            }
        }
    }
}
