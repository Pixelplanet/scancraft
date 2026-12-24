//! How deep a colour landmark really lies (`docs/reports/2026-12-23-colour-landmarks.md`).
//!
//! A colour landmark is stored at the depth-map point its feature was seen on. A few percent of the
//! features do not move with that point but as if they lay some millimetres deeper: the bright
//! streak and the outline of a round shiny part stay with the part's axis, print is seen through a
//! clear one. They flatten the relief the colour fit sees, so the fit reads too much turn.
//!
//! Two parts, both used by the joint colour + geometry fit only:
//!
//! - every landmark carries a depth uncertainty ([`LandmarkDepth::belief`]). In a fit it counts along
//!   the direction in which depth moves the feature in the image ([`depth_direction`]), so an unsure
//!   landmark still holds the pose in the other direction;
//! - its later sightings say how deep it lies ([`read_depths`]), against a pose that neither it
//!   nor the landmarks that are wrong together with it pulled.
//!
//! Which of two groups that disagree is right? What a camera sees of a surface point can lie
//! *behind* the measured surface (a reflection in a convex part, print under clear plastic), but not
//! in front of it. So of two poses the one that puts some features behind the surface beats the one
//! that puts the others in front of it, whichever group is larger.

use crate::point_to_plane::{align_joint, centred_colour_row, solve6, Mat6, PlaneTarget};
use crate::{ColourConstraints, JointColourConfig};
use glam::{DVec2, Vec2, Vec3};
use scancraft_core::{ColorCamera, Transform};

/// Pixel noise of a match, full-resolution px: what aligning an image patch leaves at best. How much
/// more it is in a frame shows in the direction in which depth does not move the matches.
pub const MATCH_PX: f64 = 0.35;
/// Depth uncertainty, mm (1 sigma), of a landmark on plain surface: the noise of the depth map ...
pub const SURE_MM: f32 = 0.3;
/// ... and of one whose depth nothing vouches for: how far behind the surface such features lie.
pub const UNSURE_MM: f32 = 3.0;
/// A feature that is not on the surface lies this far behind it, mm.
const BEHIND_MM: (f64, f64) = (1.0, 10.0);
/// How likely a landmark is off the surface before anything was seen of it: on plain surface, and
/// beside a gap or step of the depth map, where outlines, thin round parts and clear edges are.
const OFF_SHARE: f64 = 0.05;
const OFF_SHARE_UNSURE: f64 = 0.3;
/// The share of matches that are simply wrong, and the area they spread over, px^2.
const WRONG_SHARE: f64 = 0.02;
const WRONG_PX2: f64 = 200.0;
/// How likely a landmark whose sightings agree is neither on the surface nor behind it: features on a
/// crossing of two edges and the like, anywhere within reach of [`BEHIND_MM`] on both sides.
const NEITHER_SHARE: f64 = 0.01;
/// A landmark is known to lie on or behind the surface when that is this likely. Between the two its
/// depth is unsure: moving it on a mere suspicion would only ever move landmarks backwards, and turn
/// their noise into a bias.
const KNOWN: f64 = 0.9;
/// Later sightings of a landmark share the errors of its first one and of the poses: each counts as
/// a quarter of an independent one, and all together never do away with the first one's half of the
/// best one's variance, nor go below this, mm.
const SHARED: f64 = 4.0;
const READING_FLOOR_MM: f64 = 0.3;
/// A sighting further than this from every place the landmark's depth can explain is a wrong
/// match or the still background, px.
const GATE_PX: f64 = 4.0;
/// A reading this uncertain (mm) says nothing.
const READING_MAX_MM: f64 = 3.0;
/// The pose the sightings are read against lies about this near the frame's, mm at the surface.
const POSE_MM: f64 = 3.0;
/// Variance of one surface point as if its neighbours did not share its noise, mm^2: 0.5 mm, and the
/// weight the joint fit gives colour against it by default.
const SURFACE_MM2: f64 = 8.0;
/// Reach of the surface comparison between two views, mm.
const SURFACE_REACH_MM: f32 = 4.0;

/// What the surfaces of a frame and an earlier keyframe say about the motion between them, as the
/// Gauss-Newton system about `centre` (world, rotation scaled by `radius`) at the frame's pose.
#[derive(Debug, Clone, Copy)]
pub struct SurfaceHold {
    pub centre: Vec3,
    pub radius: f64,
    pub info: Mat6,
    pub pull: [f64; 6],
}

/// Compares the surface `now` (scanner frame) of a frame placed at `pose` with that of the keyframe
/// its landmarks are read against. The model would not do: a slow error of the poses goes into it as
/// well, so it always agrees with them.
pub fn surface_between(now: &[(Vec3, Vec3)], then: &PlaneTarget, pose: &Transform) -> Option<SurfaceHold> {
    let (none, cfg) = (ColourConstraints::none(), JointColourConfig::default());
    let fit = align_joint(now, then, *pose, &[SURFACE_REACH_MM], 1, Some(&cfg.terms(&none, &[0.0])));
    (fit.comparable > 0).then(|| fit.surface_hold(cfg.surface_floor, SURFACE_MM2))
}

/// One landmark seen in this frame.
#[derive(Debug, Clone, Copy)]
pub struct DepthSighting {
    /// Its surface point (world) as an earlier keyframe has it, and that keyframe's viewing ray: the
    /// world motion per mm of depth. All sightings of a frame are read against the same keyframe.
    pub world: Vec3,
    pub ray: Vec3,
    /// Where it is now, undistorted normalised image coordinates.
    pub norm: Vec2,
    /// How often it was handed from one keyframe to the next between the two: each adds to its pixel
    /// noise.
    pub links: u32,
    /// How likely it lies behind the surface as far as is known ([`LandmarkDepth::behind_share`]).
    pub behind: f64,
}

/// What one sighting says about a landmark's depth.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DepthReading {
    /// How far behind its surface point it seems to lie, mm, and the uncertainty.
    pub offset_mm: f64,
    pub sigma_mm: f64,
    /// How far beside the line of all depths it is seen, in units of its noise: a wrong match when
    /// large.
    pub across: f64,
}

/// What the sightings of a landmark said so far.
#[derive(Debug, Clone, Copy)]
pub struct LandmarkDepth {
    /// Nothing vouches for its depth: beside a gap or step of the depth map, or next to
    /// landmarks known to lie off the surface.
    pub unsure: bool,
    /// Mean and variance of the readings; no reading yet: infinite.
    mean: f64,
    var: f64,
    /// The smallest uncertainty of a single reading, mm.
    best: f64,
}

impl LandmarkDepth {
    pub fn new(unsure: bool) -> Self {
        Self { unsure, mean: 0.0, var: f64::INFINITY, best: f64::INFINITY }
    }

    /// Takes a reading in.
    pub fn note(&mut self, r: &DepthReading) {
        if !(r.sigma_mm < READING_MAX_MM) {
            return;
        }
        self.best = self.best.min(r.sigma_mm);
        let var = SHARED * r.sigma_mm * r.sigma_mm;
        if self.var.is_infinite() {
            (self.mean, self.var) = (r.offset_mm, var / SHARED);
            return;
        }
        let gain = self.var / (self.var + var);
        self.mean += gain * (r.offset_mm - self.mean);
        self.var = ((1.0 - gain) * self.var).max((0.5 * self.best * self.best).max(READING_FLOOR_MM * READING_FLOOR_MM));
    }

    /// The probability that it lies on, and behind, the surface; the rest: neither (in front).
    fn on_and_behind(&self) -> (f64, f64) {
        let off = if self.unsure { OFF_SHARE_UNSURE } else { OFF_SHARE };
        if self.var.is_infinite() {
            return (1.0 - off, off);
        }
        let sure = SURE_MM as f64;
        let on = (1.0 - off) * gauss(self.mean, self.var + sure * sure);
        let behind = off * behind_density(self.mean, self.var.sqrt());
        let front = NEITHER_SHARE / (2.0 * BEHIND_MM.1);
        let sum = on + behind + front;
        (on / sum, behind / sum)
    }

    /// How likely it lies behind the surface, never quite certain. The next frame is read with this
    /// knowledge: where a wrong group and the good landmarks pull a pose to a place between them, both
    /// seem off by a little, one behind and one in front of the surface. Only behind is possible, so
    /// from frame to frame the wrong group loses its say.
    pub fn behind_share(&self) -> f64 {
        self.on_and_behind().1.clamp(0.02, 0.98)
    }

    /// Known to lie behind the surface.
    pub fn is_behind(&self) -> bool {
        self.var.is_finite() && self.on_and_behind().1 > KNOWN
    }

    /// Known to lie on the surface: its sightings say so.
    pub fn is_on_surface(&self) -> bool {
        self.var.is_finite() && self.on_and_behind().0 > KNOWN
    }

    /// Where to take it for in a fit: mm behind its surface point, and the uncertainty of that.
    pub fn belief(&self) -> (f32, f32) {
        if self.is_behind() {
            // Its own readings place it. They hang on the poses they were read against, so they
            // hold a pose less than a measured depth does.
            return (self.mean.clamp(BEHIND_MM.0, BEHIND_MM.1) as f32, (self.var.sqrt() as f32).max(1.0));
        }
        // One on plain surface has the benefit of the doubt, but not against its sightings.
        let sure = self.is_on_surface() || !self.unsure && self.on_and_behind().0 > 0.5;
        // Not less unsure than that on the strength of readings which say neither: as long as a wrong
        // group has a part in the poses, its readings are too small.
        (0.0, if sure { SURE_MM } else { UNSURE_MM })
    }
}

/// What an unsure depth takes off a match's weight along `g`, the image motion per mm of depth: the
/// match counts with `I - k g g^T`, which is the inverse of its covariance scaled so that a landmark on
/// plain surface keeps its full weight.
pub(crate) fn depth_discount(g: DVec2, sigma_mm: f32) -> f64 {
    let (g2, sure) = (g.length_squared(), SURE_MM as f64);
    let excess = (sigma_mm as f64 * sigma_mm as f64 - sure * sure).max(0.0);
    excess / (MATCH_PX * MATCH_PX + sure * sure * g2 + excess * g2)
}

/// How a landmark's depth moves it in the image at `pose`: px per mm along `ray`.
pub fn depth_direction(camera: &ColorCamera, pose: &Transform, world: Vec3, ray: Vec3) -> Option<Vec2> {
    let c = camera.sensor_to_color(pose.rotation.inverse() * (world - pose.translation));
    if c.z <= 1.0 {
        return None;
    }
    // sensor_to_color is affine: the difference of two images is the linear part.
    let d = camera.sensor_to_color(pose.rotation.inverse() * ray) - camera.sensor_to_color(Vec3::ZERO);
    Some(Vec2::new(d.x - c.x / c.z * d.z, d.y - c.y / c.z * d.z) * (camera.intrinsics.fx / c.z))
}

fn gauss(d: f64, var: f64) -> f64 {
    (-0.5 * d * d / var).exp() / (std::f64::consts::TAU * var).sqrt()
}

/// The standard normal distribution function (to 1e-4, Abramowitz and Stegun 26.2.16).
fn normal_below(x: f64) -> f64 {
    let t = 1.0 / (1.0 + 0.33267 * x.abs());
    let above = (-0.5 * x * x).exp() / std::f64::consts::TAU.sqrt() * t * (0.4361836 + t * (-0.1201676 + t * 0.937298));
    if x > 0.0 { 1.0 - above } else { above }
}

/// Density of reading `d` for a feature anywhere in [`BEHIND_MM`].
fn behind_density(d: f64, sigma: f64) -> f64 {
    let (a, b) = BEHIND_MM;
    ((normal_below((b - d) / sigma) - normal_below((a - d) / sigma)) / (b - a)).max(0.0)
}

struct Row {
    r: DVec2,
    j: [[f64; 6]; 2],
    /// Image motion per mm of depth.
    g: DVec2,
    noise: f64,
    off: f64,
}

impl Row {
    fn at(&self, y: &[f64; 6]) -> DVec2 {
        self.r + DVec2::new((0..6).map(|a| self.j[0][a] * y[a]).sum(), (0..6).map(|a| self.j[1][a] * y[a]).sum())
    }

    /// The likelihoods of residual `r`: on the surface, behind it, a wrong match.
    fn likelihoods(&self, r: DVec2) -> (f64, f64, f64) {
        let (n2, g2, sure) = (self.noise * self.noise, self.g.length_squared(), SURE_MM as f64);
        let wrong = WRONG_SHARE / WRONG_PX2;
        let g = g2.sqrt();
        if g < 1e-6 {
            let p = gauss(r.x, n2) * gauss(r.y, n2);
            return ((1.0 - self.off) * p, self.off * p, wrong);
        }
        let along = self.g.dot(r) / g;
        let across = gauss(self.g.perp_dot(r) / g, n2);
        let on = across * gauss(along, n2 + sure * sure * g2);
        // Residual = predicted - seen, so a feature `d` mm behind its point leaves -g d.
        let behind = across * behind_density(-along / g, self.noise / g) / g;
        ((1.0 - self.off) * on, self.off * behind, wrong)
    }

    /// Adds the row's normal equations, weighted by how likely it lies on (`on`) and behind the
    /// surface; a feature behind it says nothing along its depth direction.
    fn add(&self, on: f64, behind: f64, h: &mut Mat6, b: &mut [f64; 6]) {
        let (n2, g2, sure) = (self.noise * self.noise, self.g.length_squared(), SURE_MM as f64);
        let along = if g2 > 1e-12 { self.g / g2.sqrt() } else { DVec2::X };
        let beside = along.perp();
        for (dir, w) in [(along, on / (n2 + sure * sure * g2) + if g2 > 1e-12 { 0.0 } else { behind / n2 }), (beside, (on + behind) / n2)] {
            let j: [f64; 6] = std::array::from_fn(|a| dir.x * self.j[0][a] + dir.y * self.j[1][a]);
            let r = dir.dot(self.r);
            for a in 0..6 {
                b[a] -= w * j[a] * r;
                for c in 0..6 {
                    h[a][c] += w * j[a] * j[c];
                }
            }
        }
    }
}

/// The matches of a frame and what holds its pose besides them.
struct Frame {
    rows: Vec<Row>,
    h0: Mat6,
    b0: [f64; 6],
}

/// A pose near the frame's, and how likely each row lies on and behind the surface there.
struct Settled {
    y: [f64; 6],
    shares: Vec<(f64, f64)>,
}

impl Frame {
    fn system(&self, shares: &[(f64, f64)]) -> (Mat6, [f64; 6]) {
        let (mut h, mut b) = (self.h0, self.b0);
        for (row, &(on, behind)) in self.rows.iter().zip(shares) {
            row.add(on, behind, &mut h, &mut b);
        }
        (h, b)
    }

    /// Expectation maximisation from the given shares.
    fn settle(&self, mut shares: Vec<(f64, f64)>) -> Option<Settled> {
        let mut y = [0.0; 6];
        for _ in 0..12 {
            let (h, b) = self.system(&shares);
            let next = solve6(h, b)?;
            let step = (0..6).map(|a| (next[a] - y[a]).abs()).fold(0.0, f64::max);
            y = next;
            shares = self
                .rows
                .iter()
                .map(|row| {
                    let (on, behind, wrong) = row.likelihoods(row.at(&y));
                    let sum = on + behind + wrong;
                    (on / sum, behind / sum)
                })
                .collect();
            if step < 1e-3 {
                break;
            }
        }
        Some(Settled { y, shares })
    }

    /// -2 log likelihood of the matches, and what the surface and the frame's own pose have against it.
    fn cost(&self, s: &Settled) -> f64 {
        let rows: f64 = self
            .rows
            .iter()
            .map(|row| {
                let (on, behind, wrong) = row.likelihoods(row.at(&s.y));
                -2.0 * (on + behind + wrong).ln()
            })
            .sum();
        let y = &s.y;
        rows + (0..6).map(|a| y[a] * ((0..6).map(|b| self.h0[a][b] * y[b]).sum::<f64>() - 2.0 * self.b0[a])).sum::<f64>()
    }

    /// How far the matches scatter across the direction their depth moves them in, in units of their
    /// noise.
    fn spread_across(&self, y: &[f64; 6]) -> f64 {
        1.4826 * median(self.rows.iter().map(|r| r.g.normalize_or_zero().perp_dot(r.at(y)).abs() / r.noise).collect())
    }

    /// The same along that direction, from the side of the camera only: nothing lies in front of the
    /// surface, so what seems to is noise, however many features lie behind it.
    fn spread_in_front(&self, y: &[f64; 6]) -> f64 {
        let front: Vec<f64> = self
            .rows
            .iter()
            .filter(|r| r.g.length_squared() > 1e-12)
            .map(|r| r.g.dot(r.at(y)) / (r.g.length_squared() * (r.noise * r.noise + (SURE_MM as f64).powi(2) * r.g.length_squared())).sqrt())
            .filter(|&a| a > 0.0)
            .collect();
        if front.len() < 6 { 1.0 } else { 1.4826 * median(front) }
    }

    /// The most likely of three starts: all landmarks on the surface, those whose depth was sure, and
    /// the half that seems nearest the camera.
    fn best(&self) -> Option<Settled> {
        let all = self.settle(vec![(1.0, 0.0); self.rows.len()]);
        let split = |on: &dyn Fn(&Row) -> bool| self.settle(self.rows.iter().map(|r| if on(r) { (1.0, 0.0) } else { (0.0, 1.0) }).collect());
        let sure = split(&|r| r.off < OFF_SHARE_UNSURE);
        let y = all.as_ref().map_or([0.0; 6], |a| a.y);
        let depth = |r: &Row| -r.g.dot(r.at(&y)) / (r.g.length() * r.noise).max(1e-9);
        let middle = median(self.rows.iter().map(depth).collect());
        let front = split(&|r| depth(r) <= middle);
        [all, sure, front].into_iter().flatten().min_by(|a, b| self.cost(a).total_cmp(&self.cost(b)))
    }
}

fn median(mut v: Vec<f64>) -> f64 {
    let middle = v.len() / 2;
    *v.select_nth_unstable_by(middle, f64::total_cmp).1
}

/// Reads the depth of every landmark in view of a frame placed at `pose`.
///
/// The readings are taken against the pose the surface and the landmarks *on* it agree on, found
/// near `pose` by expectation maximisation over "on the surface", "behind it" and "a wrong match",
/// from several starts: from the frame's pose alone a wrong group that is large enough to have
/// placed the frame would vouch for itself. Each landmark is then read against that pose without
/// its own part in it.
pub fn read_depths(camera: &ColorCamera, pose: &Transform, surface: Option<&SurfaceHold>, seen: &[DepthSighting]) -> Vec<Option<DepthReading>> {
    let nothing = vec![None; seen.len()];
    if seen.len() < 6 {
        return nothing;
    }
    let (centre, radius) = surface.map_or_else(
        || {
            let centre = seen.iter().map(|s| s.world).sum::<Vec3>() / seen.len() as f32;
            let spread = seen.iter().map(|s| s.world.distance_squared(centre)).sum::<f32>() / seen.len() as f32;
            (centre, spread.sqrt().max(1.0) as f64)
        },
        |s| (s.centre, s.radius),
    );
    let mut of = Vec::with_capacity(seen.len());
    let mut rows = Vec::with_capacity(seen.len());
    for (i, s) in seen.iter().enumerate() {
        let Some((r, j)) = centred_colour_row(camera, pose, s.world, s.norm, centre, radius) else { continue };
        let Some(g) = depth_direction(camera, pose, s.world, s.ray).map(|g| g.as_dvec2()) else { continue };
        let depth = if g.length_squared() > 1e-12 { (-g.dot(r) / g.length_squared()).clamp(-BEHIND_MM.1, BEHIND_MM.1) } else { 0.0 };
        if (r + g * depth).length() <= GATE_PX {
            of.push(i);
            rows.push(Row { r, j, g, noise: MATCH_PX * (1.0 + s.links as f64).sqrt(), off: s.behind });
        }
    }
    if rows.len() < 6 {
        return nothing;
    }
    let (mut h0, b0) = surface.map_or(([[0.0; 6]; 6], [0.0; 6]), |s| (s.info, s.pull));
    for (a, row) in h0.iter_mut().enumerate() {
        row[a] += 1.0 / (POSE_MM * POSE_MM);
    }
    let mut frame = Frame { rows, h0, b0 };
    let Some(mut found) = frame.best() else { return nothing };
    for spread in [Frame::spread_across, Frame::spread_in_front] {
        let noise = spread(&frame, &found.y);
        if noise > 1.0 {
            frame.rows.iter_mut().for_each(|r| r.noise *= noise.min(4.0));
            let Some(again) = frame.best() else { return nothing };
            found = again;
        }
    }
    let (h, b) = frame.system(&found.shares);
    let mut out = nothing;
    for ((i, row), &(on, behind)) in of.into_iter().zip(&frame.rows).zip(&found.shares) {
        // The same system without this landmark.
        let (mut hi, mut bi) = (h, b);
        row.add(-on, -behind, &mut hi, &mut bi);
        let g = row.g.length();
        if g < 1e-6 {
            continue;
        }
        // How well the others place it along its depth direction: j^T H^-1 j.
        let along = row.g / g;
        let j: [f64; 6] = std::array::from_fn(|a| along.x * row.j[0][a] + along.y * row.j[1][a]);
        let (Some(y), Some(hj)) = (solve6(hi, bi), solve6(hi, j)) else { continue };
        let placed = (0..6).map(|a| j[a] * hj[a]).sum::<f64>().max(0.0);
        let r = row.at(&y);
        out[i] = Some(DepthReading {
            offset_mm: -along.dot(r) / g,
            sigma_mm: (row.noise * row.noise + placed).sqrt() / g,
            across: along.perp_dot(r).abs() / row.noise,
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Mat3, Quat};
    use scancraft_core::PinholeIntrinsics;

    fn camera() -> ColorCamera {
        let intrinsics = PinholeIntrinsics { fx: 1000.0, fy: 1000.0, cx: 640.0, cy: 400.0 };
        ColorCamera { width: 1280, height: 800, intrinsics, distortion: [0.0; 5], rotation: Mat3::IDENTITY, translation: Vec3::new(-12.0, 0.0, 0.0) }
    }

    /// `rand` in -1..1, repeatable.
    struct Rng(u64);
    impl Rng {
        fn next(&mut self) -> f32 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            (self.0 % 20_001) as f32 / 10_000.0 - 1.0
        }
    }

    /// World <- sensor after the object turned by `deg` about a vertical axis 320 mm in front of the
    /// scanner, whose first frame is the world.
    fn turned(deg: f32) -> Transform {
        let (q, axis) = (Quat::from_rotation_z(-deg.to_radians()), Vec3::new(0.0, 320.0, 0.0));
        Transform::from_rotation_translation(q, axis - q * axis)
    }

    /// Features on a round object, first seen in the first frame and now at `pose`: `behind[i]` mm
    /// behind the surface point stored for them, 0.3 px of noise.
    fn sightings(pose: &Transform, behind: &[f32], unsure: bool) -> Vec<DepthSighting> {
        noisy_sightings(pose, behind, unsure, 0.5, 77)
    }

    fn noisy_sightings(pose: &Transform, behind: &[f32], unsure: bool, noise_px: f32, seed: u64) -> Vec<DepthSighting> {
        let camera = camera();
        let eye = camera.color_to_sensor(Vec3::ZERO);
        let mut rng = Rng(seed);
        behind
            .iter()
            .map(|d| {
                let (x, z) = (30.0 * rng.next(), 35.0 * rng.next());
                let world = Vec3::new(x, 320.0 - (40.0f32 * 40.0 - x * x).sqrt(), z);
                let ray = (world - eye) / (world - eye).y;
                let c = camera.sensor_to_color(pose.inverse().transform_point3(world + ray * *d));
                let noise = Vec2::new(rng.next(), rng.next()) * (noise_px / camera.intrinsics.fx);
                DepthSighting { world, ray, norm: Vec2::new(c.x / c.z, c.y / c.z) + noise, links: 0, behind: LandmarkDepth::new(unsure && *d > 0.0).behind_share() }
            })
            .collect()
    }

    /// The pose the sightings give a frame when their landmarks are taken for what is believed of
    /// them (offset, uncertainty), from `start`.
    fn placed(camera: &ColorCamera, start: Transform, seen: &[DepthSighting], beliefs: &[(f32, f32)]) -> Transform {
        let c = Vec3::new(0.0, 280.0, 0.0);
        let mut pose = start;
        for _ in 0..5 {
            let (mut h, mut b) = ([[0.0; 6]; 6], [0.0; 6]);
            for (s, &(offset, sigma)) in seen.iter().zip(beliefs) {
                let world = s.world + s.ray * offset;
                let (r, j) = centred_colour_row(camera, &pose, world, s.norm, c, 30.0).unwrap();
                let g = depth_direction(camera, &pose, world, s.ray).unwrap().as_dvec2();
                let (on, behind) = if sigma > SURE_MM { (0.0, 1.0) } else { (1.0, 0.0) };
                Row { r, j, g, noise: MATCH_PX, off: 0.0 }.add(on, behind, &mut h, &mut b);
            }
            let y = solve6(h, b).unwrap().map(|v| v as f32);
            let turn = Quat::from_scaled_axis(Vec3::new(y[0], y[1], y[2]) / 30.0);
            pose = Transform::from_rotation_translation((turn * pose.rotation).normalize(), c + turn * (pose.translation - c) + Vec3::new(y[3], y[4], y[5]));
        }
        pose
    }

    fn offsets(readings: &[Option<DepthReading>]) -> Vec<f64> {
        readings.iter().map(|r| r.expect("a reading").offset_mm).collect()
    }

    #[test]
    fn sightings_show_how_deep_a_landmark_lies() {
        let truth = turned(8.0);
        let behind: Vec<f32> = (0..48).map(|i| if i < 40 { 0.0 } else { 5.0 }).collect();
        // Read at a pose the wrong ones have pulled.
        let readings = read_depths(&camera(), &turned(8.2), None, &sightings(&truth, &behind, false));
        for (d, want) in offsets(&readings).into_iter().zip(&behind) {
            assert!((d - *want as f64).abs() < 1.5, "read {d:.2} mm, true {want}");
        }
        assert!(readings.iter().flatten().all(|r| r.sigma_mm < 1.0 && r.across < 5.0));
    }

    /// The frame was placed where the wrong group fits, and that group is the larger one: what is seen
    /// may lie behind the surface but not in front of it, so the others are the ones on it.
    #[test]
    fn a_larger_wrong_group_does_not_make_the_good_landmarks_wrong() {
        let camera = camera();
        let truth = turned(8.0);
        let behind: Vec<f32> = (0..45).map(|i| if i % 3 == 0 { 0.0 } else { 5.0 }).collect();
        let seen = sightings(&truth, &behind, false);
        // The pose the 30 wrong ones agree on when all are taken for surface points.
        let wrong: Vec<DepthSighting> = seen.iter().zip(&behind).filter(|(_, d)| **d > 0.0).map(|(s, _)| *s).collect();
        let pulled = placed(&camera, truth, &wrong, &vec![(0.0, SURE_MM); wrong.len()]);
        let mut all_right = true;
        for (d, want) in offsets(&read_depths(&camera, &pulled, None, &seen)).into_iter().zip(&behind) {
            all_right &= (d - *want as f64).abs() < 2.0;
        }
        assert!(all_right, "{:?}", offsets(&read_depths(&camera, &pulled, None, &seen)));
    }

    /// Half the landmarks lie behind the surface and nothing tells them from the others at first: the
    /// frames are placed between the two groups. What was read so far goes into the next reading, so
    /// within a few degrees the wrong group is known and the pose is right.
    #[test]
    fn from_frame_to_frame_the_wrong_group_loses_its_say() {
        let camera = camera();
        let behind: Vec<f32> = (0..48).map(|i| if i % 2 == 0 { 0.0 } else { 5.0 }).collect();
        let mut depths = vec![LandmarkDepth::new(false); behind.len()];
        let mut off = 0.0;
        for frame in 1..=40 {
            let truth = turned(0.25 * frame as f32);
            let mut seen = noisy_sightings(&truth, &behind, false, 1.0, 77 + frame);
            seen.iter_mut().zip(&depths).for_each(|(s, d)| s.behind = d.behind_share());
            let pose = placed(&camera, truth, &seen, &depths.iter().map(LandmarkDepth::belief).collect::<Vec<_>>());
            off = pose.rotation.angle_between(truth.rotation).to_degrees();
            for (d, r) in depths.iter_mut().zip(read_depths(&camera, &pose, None, &seen)) {
                r.iter().for_each(|r| d.note(r));
            }
        }
        let known = |wrong: bool| depths.iter().zip(&behind).filter(|(d, b)| (**b > 0.0) == wrong && d.is_behind()).count();
        assert!(known(true) >= 22 && known(false) == 0, "{} of 24 wrong ones known, {} good ones taken for wrong", known(true), known(false));
        assert!(off < 0.9, "the pose is {off:.2} deg off");
    }

    /// A landmark is read against what the others say of the pose: where it is seen elsewhere, its
    /// reading moves by all of that, even among few landmarks.
    #[test]
    fn a_landmark_has_no_part_in_the_pose_it_is_read_against() {
        let (camera, truth) = (camera(), turned(8.0));
        let mut seen = sightings(&truth, &[0.0; 9], false);
        let read = |seen: &[DepthSighting]| read_depths(&camera, &truth, None, seen)[4].unwrap().offset_mm;
        let before = read(&seen);
        let g = depth_direction(&camera, &truth, seen[4].world, seen[4].ray).unwrap();
        seen[4].norm += g * (0.5 / camera.intrinsics.fx);
        let moved = read(&seen) - before;
        assert!((moved - 0.5).abs() < 0.05, "seen as if 0.5 mm deeper, read {moved:.2} mm deeper");
    }

    /// Print under a clear part: every feature lies 5 mm behind the surface and is known to, and the
    /// frame was placed where they would lie on it. How deep they lie only the surface tells: here two
    /// walls and a top.
    #[test]
    fn the_surface_of_two_views_shows_what_the_landmarks_agree_to_hide() {
        let camera = camera();
        let truth = turned(15.0);
        let mut walls = Vec::new();
        for i in -20..=20 {
            for k in -20..=20 {
                let (a, z) = (1.5 * i as f32, 1.5 * k as f32);
                walls.push((Vec3::new(a, 290.0 + a.abs(), z), Vec3::new(a.signum(), -1.0, 0.0).normalize()));
                walls.push((Vec3::new(a, 320.0 + z, 32.0), Vec3::Z));
            }
        }
        let then = PlaneTarget::new(walls.iter().map(|w| w.0).collect(), walls.iter().map(|w| w.1).collect());
        let back = truth.inverse();
        let now: Vec<(Vec3, Vec3)> = walls.iter().map(|(p, n)| (back.transform_point3(*p), back.rotation * *n)).collect();
        let mut seen = sightings(&truth, &[5.0; 12], true);
        seen.iter_mut().for_each(|s| s.behind = 0.98);
        let pulled = placed(&camera, truth, &seen, &[(0.0, SURE_MM); 12]);
        let part = truth.inverse().transform_point3(Vec3::new(0.0, 290.0, 0.0));
        let (deg, mm) = crate::pivot_diff(&pulled, &truth, part);
        assert!(mm > 0.5, "the landmarks have to pull the pose: {deg:.2} deg, {mm:.2} mm");
        let read = |hold: Option<&SurfaceHold>| median(offsets(&read_depths(&camera, &pulled, hold, &seen)));
        let hold = surface_between(&now, &then, &pulled).expect("the two surfaces meet");
        assert!((read(Some(&hold)) - 5.0).abs() < 1.0, "read {:.2} mm with the surface", read(Some(&hold)));
        assert!((read(None) - 5.0).abs() > 2.0, "read {:.2} mm without it", read(None));
        assert!(surface_between(&[], &then, &pulled).is_none());
    }

    /// A match far from every place the landmark can show is no sighting of it.
    #[test]
    fn a_far_match_is_not_read() {
        let (camera, truth) = (camera(), turned(8.0));
        let mut seen = sightings(&truth, &[0.0; 20], false);
        let before = offsets(&read_depths(&camera, &truth, None, &seen));
        seen[4].norm.y += 6.0 / camera.intrinsics.fx;
        let after = read_depths(&camera, &truth, None, &seen);
        assert!(after[4].is_none());
        assert!(after.iter().zip(&before).enumerate().all(|(i, (a, b))| i == 4 || (a.unwrap().offset_mm - b).abs() < 0.5));
    }

    /// More noise than a match has at best shows in the readings' uncertainty, across the direction of
    /// the depth and along it, there from what seems to lie in front of the surface.
    #[test]
    fn noisy_matches_make_unsure_readings() {
        let camera = camera();
        let truth = turned(8.0);
        let behind: Vec<f32> = (0..60).map(|i| if i % 4 == 0 { 5.0 } else { 0.0 }).collect();
        let sigma = |across: f32, along: f32| {
            let mut rng = Rng(4711);
            let mut seen = sightings(&truth, &behind, false);
            // The object turns about the vertical: depth moves its features sideways.
            seen.iter_mut().for_each(|s| s.norm += Vec2::new(along * rng.next(), across * rng.next()) / camera.intrinsics.fx);
            let sigmas = read_depths(&camera, &truth, None, &seen).iter().flatten().map(|r| r.sigma_mm).collect();
            median(sigmas)
        };
        let clean = sigma(0.0, 0.0);
        assert!(sigma(3.0, 0.0) > 1.5 * clean, "across: {:.2} mm, clean {clean:.2}", sigma(3.0, 0.0));
        assert!(sigma(0.0, 3.0) > 1.5 * clean, "along: {:.2} mm, clean {clean:.2}", sigma(0.0, 3.0));
    }

    #[test]
    fn a_landmark_is_believed_on_what_its_sightings_say() {
        let reading = |offset_mm: f64, sigma_mm: f64| DepthReading { offset_mm, sigma_mm, across: 0.0 };
        assert_eq!(LandmarkDepth::new(false).belief(), (0.0, SURE_MM));
        assert_eq!(LandmarkDepth::new(true).belief(), (0.0, UNSURE_MM));
        // Beside a gap, but its sightings put it on the surface.
        let mut good = LandmarkDepth::new(true);
        (0..6).for_each(|_| good.note(&reading(0.2, 0.8)));
        assert!(good.is_on_surface() && !good.is_behind());
        assert_eq!(good.belief(), (0.0, SURE_MM));
        // On plain surface as far as the depth map tells, but it moves as if 5 mm behind it.
        let mut bad = LandmarkDepth::new(false);
        bad.note(&reading(5.0, 2.8));
        assert!(!bad.is_behind(), "one unsure reading says little");
        (0..6).for_each(|_| bad.note(&reading(4.8, 1.0)));
        assert!(bad.is_behind());
        let (offset, sigma) = bad.belief();
        assert!((offset - 4.8).abs() < 0.5 && sigma >= 1.0, "{offset} +- {sigma}");
        // In front of its surface point is nothing a feature can be: it is not corrected.
        let mut front = LandmarkDepth::new(false);
        (0..6).for_each(|_| front.note(&reading(-5.0, 1.0)));
        assert!(!front.is_behind() && !front.is_on_surface());
        assert_eq!(front.belief(), (0.0, UNSURE_MM), "but it counts for less");
        // Behind the surface or not? Not moved on a suspicion.
        let mut doubtful = LandmarkDepth::new(false);
        (0..6).for_each(|_| doubtful.note(&reading(2.4, 1.0)));
        assert_eq!(doubtful.belief(), (0.0, UNSURE_MM));
        // Many equal readings are not many independent ones.
        let mut many = LandmarkDepth::new(false);
        (0..500).for_each(|_| many.note(&reading(2.0, 2.0)));
        assert!(many.var.sqrt() >= 0.99, "{}", many.var.sqrt());
    }
}
