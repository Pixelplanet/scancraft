//! The rule on made-up turntable passes with a known truth: every part of the list keeps every point
//! of its surface, and the still things around it go.
//!
//! `cargo test --release -p scancraft-slam still -- --nocapture`

use crate::carve::FreeSpaceView;
use crate::{Keyframe, PackedPoint, Tracker, TrackerConfig};
use glam::{Mat3, Quat, Vec3};
use rayon::prelude::*;
use scancraft_core::{DepthMap, PinholeIntrinsics, Transform};

type Shape = Box<dyn Fn(Vec3) -> f32 + Sync + Send>;

fn tube(p: Vec3, r: f32, lo: f32, hi: f32) -> f32 {
    let d = glam::Vec2::new(p.truncate().length() - r, (p.z - 0.5 * (lo + hi)).abs() - 0.5 * (hi - lo));
    d.max(glam::Vec2::ZERO).length() + d.max_element().min(0.0)
}

fn slab(p: Vec3, centre: [f32; 3], half: [f32; 3], yaw_deg: f32) -> f32 {
    let q = (Quat::from_rotation_z(-yaw_deg.to_radians()) * (p - Vec3::from(centre))).abs() - Vec3::from(half);
    q.max(Vec3::ZERO).length() + q.max_element().min(0.0)
}

/// An open vessel: a cylinder hollowed from above, walls and floor 4 mm.
fn cup(p: Vec3, r: f32, h: f32) -> f32 {
    tube(p, r, 0.0, h).max(-tube(p, r - 4.0, 4.0, h + 10.0))
}

fn bowl(p: Vec3, r: f32) -> f32 {
    let c = p - Vec3::new(0.0, 0.0, r + 2.0);
    ((c.length() - r).abs() - 2.0).max(c.z)
}

fn cylinder(r: f32, h: f32) -> Shape {
    Box::new(move |p| tube(p, r, 0.0, h))
}

/// What stands around the turntable, nothing nearer to the axis than `clear` mm.
fn room(clear: f32) -> Shape {
    let at = move |mm: f32| clear + mm;
    Box::new(move |p| {
        slab(p, [-45.0, at(42.0), 55.0], [85.0, 6.0, 90.0], 12.0)
            .min(slab(p, [70.0, at(45.0), 112.0], [70.0, 5.0, 6.0], 0.0))
            .min(tube(p - Vec3::new(0.72 * at(20.0), 0.75 * at(20.0), 0.0), 13.0, -8.0, 90.0))
            .min(slab(p, [-at(25.0), 20.0, 18.0], [25.0, 35.0, 26.0], 0.0))
            .min(slab(p, [at(33.0), -10.0, 2.0], [32.0, 50.0, 10.0], -8.0))
    })
}

struct Pass {
    part: Shape,
    still: Shape,
    /// The part's surface that gives no depth (part frame, point and outward normal).
    black: Box<dyn Fn(Vec3, Vec3) -> bool + Sync + Send>,
    /// The platter's angle in each frame, degrees; `None`: the frame was lost.
    turn: Vec<Option<f32>>,
    /// Where the scanner stands in frame i of n: moved by mm and turned by degrees about z.
    scanner: Box<dyn Fn(usize) -> (Vec3, f32) + Sync + Send>,
    /// The error of the pose of frame i: moved by mm, turned by degrees about z.
    wrong: Box<dyn Fn(usize) -> (Vec3, f32) + Sync + Send>,
    distance_mm: f32,
    elevation_deg: f32,
    /// The projector stands this far to the right of the camera: no depth where it does not reach. 0: it is
    /// where the camera is.
    projector_mm: f32,
}

impl Pass {
    fn of(part: Shape) -> Self {
        Self {
            part,
            still: room(130.0),
            black: Box::new(|_, _| false),
            turn: turning(180, 2.0),
            scanner: Box::new(|_| (Vec3::ZERO, 0.0)),
            wrong: Box::new(|_| (Vec3::ZERO, 0.0)),
            distance_mm: 330.0,
            elevation_deg: 18.0,
            projector_mm: 0.0,
        }
    }

    fn pose_in_room(&self, i: usize) -> Transform {
        let target = Vec3::new(0.0, 0.0, 40.0);
        let e = self.elevation_deg.to_radians();
        let at = target + self.distance_mm * Vec3::new(0.0, -e.cos(), e.sin());
        let forward = (target - at).normalize();
        let right = forward.cross(Vec3::Z).normalize();
        let base = Transform::from_rotation_translation(Quat::from_mat3(&Mat3::from_cols(right, forward, right.cross(forward))), at);
        let (moved, deg) = (self.scanner)(i);
        let q = Quat::from_rotation_z(deg.to_radians());
        Transform::from_rotation_translation(q * base.rotation, q * base.translation + moved)
    }

    fn frame(&self, i: usize) -> Option<(Keyframe, DepthMap)> {
        const W: usize = 160;
        const H: usize = 128;
        const F: f32 = 164.0;
        let sensor = self.pose_in_room(i);
        let to_part = Quat::from_rotation_z(-self.turn[i]?.to_radians());
        let part = |p: Vec3| (self.part)(to_part * p);
        let scene = |p: Vec3| part(p).min((self.still)(p));
        let mut depth = vec![0u16; W * H];
        let mut points = Vec::new();
        for (n, depth) in depth.iter_mut().enumerate() {
            let ray = Vec3::new(((n % W) as f32 - 80.0) / F, 1.0, -((n / W) as f32 - 64.0) / F);
            let dir = sensor.rotation * ray;
            let mut t = 150.0;
            for _ in 0..96 {
                let d = scene(sensor.translation + dir * t);
                t += 0.9 * d / ray.length();
                if d < 0.05 || t > 620.0 {
                    break;
                }
            }
            let p = sensor.translation + dir * t;
            if scene(p) > 0.5 || !(200.0..600.0).contains(&t) {
                continue;
            }
            let e = 0.2;
            let normal = Vec3::new(scene(p + Vec3::X * e) - scene(p - Vec3::X * e), scene(p + Vec3::Y * e) - scene(p - Vec3::Y * e), scene(p + Vec3::Z * e) - scene(p - Vec3::Z * e)).normalize_or_zero();
            // (A scanner gives no depth on what it sees at a very flat angle.)
            if normal.dot(-dir.normalize()) < 0.3 {
                continue;
            }
            if part(p) < 0.5 && (self.black)(to_part * p, to_part * normal) {
                continue;
            }
            if self.projector_mm > 0.0 {
                let light = sensor.transform_point3(Vec3::X * self.projector_mm);
                let (way, mut done) = ((p - light).length(), 40.0);
                while done < way - 2.0 {
                    let d = scene(light + (p - light) / way * done);
                    if d < 0.05 {
                        break;
                    }
                    done += d.max(0.3);
                }
                if done < way - 2.0 {
                    continue;
                }
            }
            // (Half a mm of noise from a hash.)
            let h = (n as u64 ^ (i as u64) << 20).wrapping_mul(0x9E37_79B9_7F4A_7C15);
            let t = t + ((h >> 40) as f32 / (1 << 24) as f32 - 0.5) * 0.5;
            *depth = (t * 10.0) as u16;
            points.push(PackedPoint::new(ray * t, sensor.rotation.inverse() * normal));
        }
        let k = PinholeIntrinsics { fx: F, fy: F, cx: 80.0, cy: 64.0 };
        let depth = DepthMap::new(W as u32, H as u32, 0.1, depth).with_intrinsics(k);
        let (moved, deg) = (self.wrong)(i);
        let q = Quat::from_rotation_z(deg.to_radians()) * to_part;
        let view = FreeSpaceView::from_depth(&depth, 1);
        let keyframe = Keyframe {
            id: i as u64,
            pose: Transform::from_rotation_translation((q * sensor.rotation).normalize(), q * sensor.translation + moved),
            rmse_mm: 0.1,
            visibility_conflict: 0.0,
            new_points: 0,
            discarded: false,
            keyframe: true,
            imu: None,
            centroid: Vec3::ZERO,
            registration: points[..1.min(points.len())].to_vec(),
            points,
            fill: None,
            view,
            coarse_voxels: None,
            leave_out_still: false,
        };
        Some((keyframe, depth))
    }

    fn frames(&self) -> Vec<Keyframe> {
        (0..self.turn.len()).into_par_iter().filter_map(|i| Some(self.frame(i)?.0)).collect()
    }

    /// How far a point of the pass is off the part's surface at best, over the errors its poses had.
    fn off_part(&self, p: Vec3) -> f32 {
        (0..self.turn.len()).step_by((self.turn.len() / 24).max(1)).map(|i| {
            let (moved, deg) = (self.wrong)(i);
            (self.part)(Quat::from_rotation_z(-deg.to_radians()) * (p - moved)).abs()
        }).fold(f32::MAX, f32::min)
    }

    /// The rule alone on the points of every frame (but the frames `off`, which show the part at a wrong place).
    fn judge(&self, off: &std::ops::Range<usize>) -> Seen {
        let mut things = super::StillThings::default();
        let frames: Vec<_> = (0..self.turn.len()).into_par_iter().filter_map(|i| Some((i, self.frame(i)?.0))).collect();
        let frames: Vec<_> = frames.into_iter().map(|(i, k)| {
            let points: Vec<_> = k.points.iter().map(PackedPoint::unpack).collect();
            let tag = things.observe(&k.pose, [&points, &[]]).0;
            (i, k.pose, points, tag)
        }).collect();
        let (mut part, mut room) = ([0; 2], [0; 2]);
        for (i, pose, points, tag) in frames {
            let (to_part, sensor) = (Quat::from_rotation_z(-self.turn[i].unwrap().to_radians()), self.pose_in_room(i));
            for (p, _) in points {
                let of_part = (self.part)(to_part * sensor.transform_point3(p)).abs() < 1.0;
                if of_part && off.contains(&i) {
                    continue;
                }
                let n = if of_part { &mut part } else { &mut room };
                n[0] += 1;
                n[1] += !things.keeps(tag, pose.transform_point3(p)) as usize;
            }
        }
        Seen { part: part[0], part_lost: part[1], room: room[0], room_gone: room[1] as f32 / room[0].max(1) as f32 }
    }

    /// The same through the whole tracker: its finished cloud with the rule and without.
    fn check(&self, name: &str) -> Seen {
        let frames = self.frames();
        let cloud = |on: bool| {
            let frames = frames.iter().map(|k| Keyframe { leave_out_still: on, ..k.clone() }).collect();
            let t = Tracker::from_keyframes(config(), frames);
            let points: Vec<Vec3> = t.fused_points().iter().map(|p| p.position.into()).collect();
            (points, t.still_points_left_out())
        };
        let ((all, none), (kept, out)) = (cloud(false), cloud(true));
        assert_eq!(none, 0);
        assert_eq!(all.len(), kept.len() + out, "{name}: what is shown and what is left out are the cloud without the rule");
        let bits = |p: &Vec3| p.to_array().map(f32::to_bits);
        let left: std::collections::HashSet<_> = kept.iter().map(bits).collect();
        let (part, room): (Vec<Vec3>, Vec<Vec3>) = all.iter().partition(|p| self.off_part(**p) < 3.0);
        let gone = |points: &[Vec3]| points.iter().filter(|p| !left.contains(&bits(p))).count();
        Seen { part: part.len(), part_lost: gone(&part), room: room.len(), room_gone: gone(&room) as f32 / room.len().max(1) as f32 }
    }
}

fn config() -> TrackerConfig {
    TrackerConfig { fusion_voxel_mm: 2.0, ..Default::default() }
}

struct Seen {
    part: usize,
    part_lost: usize,
    room: usize,
    room_gone: f32,
}

impl Seen {
    /// The part is whole, and at least `share` of what stands around it is gone.
    fn whole(&self, name: &str, share: f32) {
        println!("{name}: part {} points, {} lost; around it {}, {:.1} % gone", self.part, self.part_lost, self.room, 100.0 * self.room_gone);
        assert!(self.part > 500, "{name}: only {} points of the part", self.part);
        assert_eq!(self.part_lost, 0, "{name}: points of the part are gone");
        assert!(self.room_gone >= share, "{name}: only {:.3} of the surroundings gone", self.room_gone);
    }
}

fn turning(frames: usize, step_deg: f32) -> Vec<Option<f32>> {
    (0..frames).map(|i| Some(i as f32 * step_deg)).collect()
}

/// The parts, and how far each reaches from the axis, mm.
fn parts() -> Vec<(&'static str, f32, Shape)> {
    vec![
        ("cylinder", 45.0, cylinder(45.0, 90.0)),
        ("wide cylinder", 95.0, cylinder(95.0, 40.0)),
        ("open cup", 60.0, Box::new(|p| cup(p, 60.0, 70.0))),
        ("bowl", 82.0, Box::new(|p| bowl(p, 80.0))),
        ("ring", 92.0, Box::new(|p| glam::Vec2::new(p.truncate().length() - 85.0, p.z - 12.0).length() - 7.0)),
        ("cylinder off the centre", 77.0, Box::new(|p| tube(p - Vec3::new(45.0, 10.0, 0.0), 30.0, 0.0, 80.0))),
        ("two boxes off the centre", 88.0, Box::new(|p| slab(p, [60.0, 0.0, 30.0], [20.0, 30.0, 30.0], 20.0).min(slab(p, [-30.0, 40.0, 20.0], [15.0, 15.0, 20.0], 0.0)))),
        ("overhanging plate", 122.0, Box::new(|p| tube(p, 20.0, 0.0, 60.0).min(slab(p, [10.0, 0.0, 65.0], [105.0, 40.0, 5.0], 0.0)))),
        ("mushroom", 115.0, Box::new(|p| tube(p, 20.0, 0.0, 50.0).min(tube(p, 115.0, 50.0, 60.0)))),
        ("one long thin arm", 125.0, Box::new(|p| tube(p, 25.0, 0.0, 70.0).min(slab(p, [62.0, 0.0, 50.0], [62.0, 3.0, 4.0], 0.0)))),
        ("thin rod on the axis", 41.0, Box::new(|p| tube(p, 3.0, 0.0, 110.0).min(slab(p, [0.0, 0.0, 5.0], [35.0, 20.0, 5.0], 0.0)))),
        ("half a shell", 75.0, Box::new(|p| cup(p, 75.0, 70.0).max(p.y))),
        ("black mug, white inside", 60.0, Box::new(|p| cup(p, 60.0, 70.0))),
        ("black dish, white inside, with a knob", 110.0, Box::new(|p| cup(p, 110.0, 30.0).min(slab(p, [35.0, 0.0, 15.0], [12.0, 12.0, 15.0], 0.0)))),
        ("light platter with a block", 105.0, Box::new(|p| tube(p, 105.0, -8.0, 0.0).min(slab(p, [30.0, 0.0, 25.0], [20.0, 25.0, 25.0], 0.0)))),
    ]
}

/// What gives no depth on a black part that is white inside: all but what faces the axis, and the knob.
fn white_inside(p: Vec3, n: Vec3) -> bool {
    p.truncate().dot(n.truncate()) > -0.5 * p.truncate().length() && p.truncate().length() > 50.0
}

/// Every part of [`parts`] in a pass changed by `change` (which gets the part's reach too): whole, and
/// `share` of what is around it gone.
fn all_parts(what: &str, share: f32, change: impl Fn(&mut Pass, f32) + Sync) {
    each_part(what, share, change, |pass, _| pass.judge(&(0..0)));
}

fn each_part(what: &str, share: f32, change: impl Fn(&mut Pass, f32) + Sync, look: impl Fn(&Pass, &str) -> Seen + Sync) {
    let only = std::env::var("STILL_PART").unwrap_or_default();
    let seen: Vec<_> = parts().into_par_iter().filter(|(name, ..)| name.contains(&only)).map(|(name, reach, part)| {
        let mut pass = Pass::of(part);
        if name.starts_with("black") {
            pass.black = Box::new(white_inside);
        }
        change(&mut pass, reach);
        let name = format!("{what}, {name}");
        let seen = look(&pass, &name);
        (name, seen)
    }).collect();
    seen.iter().for_each(|(name, seen)| seen.whole(name, share));
}

#[test]
fn no_part_loses_a_point_and_what_stands_around_it_goes() {
    // (The posts and what stands straight across look round where they are nearest.)
    each_part("even", 0.75, |_, _| (), Pass::check);
}

#[test]
fn poses_that_drift() {
    // 2 degrees and 5 mm over the turn, and a little from frame to frame.
    all_parts("drift", 0.65, |pass, _| pass.wrong = Box::new(|i| {
        let (turn, shake) = (i as f32 / 180.0, |k: usize| ((i * k) % 17) as f32 / 8.0 - 1.0);
        (Vec3::new(4.0, -3.0, 0.0) * turn + 0.3 * Vec3::new(shake(5), shake(7), shake(11)), 2.0 * turn + 0.1 * shake(3))
    }));
}

#[test]
fn poses_that_are_wrong() {
    // More drift than a good pass has: it may leave more in, but takes nothing of the part.
    all_parts("strong drift", 0.0, |pass, _| pass.wrong = Box::new(|i| (Vec3::new(10.0, -8.0, 0.0) * (i as f32 / 180.0), 5.0 * i as f32 / 180.0)));
    // Two frames far off.
    let two_off = |pass: &mut Pass, _| pass.wrong = Box::new(|i| if i == 50 || i == 110 { (Vec3::new(25.0, 10.0, 0.0), 12.0) } else { (Vec3::ZERO, 0.0) });
    each_part("two frames off", 0.6, two_off, Pass::check);
}

#[test]
fn uneven_speed_and_stops() {
    all_parts("stop and go", 0.7, |pass, _| {
        let mut at = 0.0;
        pass.turn = (0..220).map(|i| {
            at += match i % 40 { 0..15 => 0.0, 15..30 => 1.5, _ => 6.0 };
            Some(at)
        }).collect();
    });
}

#[test]
fn turning_back() {
    all_parts("turning back", 0.7, |pass, _| pass.turn = (0..200).map(|i| Some(130.0 * (i as f32 * 0.03).sin())).collect());
}

#[test]
fn a_turntable_that_stands_at_first_and_frames_lost() {
    all_parts("late start, frames lost", 0.7, |pass, _| {
        pass.turn = (0..200).map(|i| (!(60..75).contains(&i) && i % 7 != 0).then_some((i as f32 - 30.0).max(0.0) * 2.2)).collect();
    });
}

#[test]
fn a_scanner_moved_by_hand() {
    all_parts("moved scanner", 0.5, |pass, _| {
        // It stands, is moved to another place while the platter turns, stands again, and is held in the hand.
        pass.turn = turning(300, 2.0);
        pass.scanner = Box::new(|i| {
            let moved = (i.saturating_sub(135)).min(10) as f32 * 2.0;
            let hand = i.saturating_sub(280) as f32;
            (Vec3::new(2.0 * moved + 1.5 * hand, 1.0 * moved, 1.5 * moved + 10.0 * (hand * 0.2).sin()), 0.7 * moved - 0.5 * hand)
        });
    });
}

#[test]
fn round_parts_seen_unevenly() {
    // The projector beside the camera sees other parts of a round inside than the camera does.
    all_parts("projector beside", 0.7, |pass, _| pass.projector_mm = 120.0);
    // The scanner looks past the axis: the picture ends 70 mm beside it.
    all_parts("cut at one side", 0.5, |pass, _| pass.scanner = Box::new(|_| (Vec3::new(-90.0, 0.0, 0.0), 0.0)));
}

#[test]
fn still_things_right_beside_the_part() {
    all_parts("8 mm beside", 0.45, |pass, reach| pass.still = room(reach + 8.0));
}

#[test]
fn a_still_thing_under_an_overhang() {
    // 3 to 5 mm below what turns over it.
    for (name, top) in [("mushroom", 46.0), ("overhanging plate", 55.0), ("one long thin arm", 43.0)] {
        let part = parts().into_iter().find(|p| p.0 == name).unwrap().2;
        let still = room(130.0);
        let block = move |p| slab(p, [-70.0, 45.0, 0.5 * top - 5.0], [25.0, 20.0, 0.5 * top + 5.0], 0.0);
        let pass = Pass { still: Box::new(move |p| still(p).min(block(p))), ..Pass::of(part) };
        pass.check(&format!("over a block, {name}")).whole(name, 0.7);
    }
}

#[test]
fn a_scanner_raised_or_lowered_along_the_axis_starts_a_new_stand() {
    // Wide base z=0..25 (r=115) under a high still shelf z=35..65 (r=85): lowering the scanner along the
    // axis must start a new stand, not shift the first stand's height limit down onto the base.
    let part: Shape = Box::new(|p| tube(p, 115.0, 0.0, 25.0).min(tube(p, 22.0, 25.0, 95.0)));
    let still = room(140.0);
    let shelf = |p| slab(p, [10.0, 85.0, 50.0], [50.0, 8.0, 15.0], 0.0);
    let mut pass = Pass::of(part);
    pass.still = Box::new(move |p| still(p).min(shelf(p)));
    pass.elevation_deg = 15.0;
    pass.turn = turning(280, 2.0);
    pass.scanner = Box::new(|i| (Vec3::new(0.0, 0.0, if i < 100 { 0.0 } else { -60.0 }), 0.0));
    pass.judge(&(0..0)).whole("lowered along axis (judge)", 0.5);
    pass.check("lowered along axis (tracker)").whole("lowered along axis (tracker)", 0.5);
}

#[test]
fn an_off_axis_black_cup_loses_nothing() {
    // A black mug shifted 12 mm off the axis (white inside): lost 19 % in `judge` and 17 % in `check`
    // before radius-dependent ALONG_TURN, normal agreement on `again`, and full-window steady gating.
    let mut mug = Pass::of(Box::new(|p| cup(p - Vec3::X * 12.0, 60.0, 70.0)));
    mug.black = Box::new(white_inside);
    mug.elevation_deg = 25.0;
    mug.judge(&(0..0)).whole("off-axis black mug (judge)", 0.65);
    mug.check("off-axis black mug (tracker)").whole("off-axis black mug (tracker)", 0.65);

    // Also an off-axis hollow cylinder whose entire outside is black (lost 74 % in `judge`, 75 % in `check`).
    let mut cyl = Pass::of(Box::new(|p| {
        let q = p - Vec3::X * 12.0;
        tube(q, 56.0, 0.0, 70.0).max(-tube(q, 52.0, -5.0, 75.0))
    }));
    cyl.black = Box::new(|p, n| {
        let q = p - Vec3::X * 12.0;
        q.truncate().dot(n.truncate()) > -0.3 * q.truncate().length()
    });
    cyl.elevation_deg = 22.0;
    cyl.judge(&(0..0)).whole("off-axis black cylinder (judge)", 0.65);
    cyl.check("off-axis black cylinder (tracker)").whole("off-axis black cylinder (tracker)", 0.65);
}

#[test]
fn a_turning_flat_face_loses_nothing() {
    // D-shaped black-outside cup: turning back and forth lost 42 % in `judge` and 33 % in `check`, and
    // 1.5 turns (540 deg) lost 16 % in `judge`, before mod-360 disjoint windows and half-window normal checks.
    let d_cup = || -> Shape {
        Box::new(|p| tube(p, 80.0, 0.0, 60.0).max(p.y - 54.0).max(-(tube(p, 76.0, 4.0, 70.0).max(p.y - 50.0))))
    };
    let mut back_forth = Vec::new();
    for i in 0..=30 { back_forth.push(Some(-30.0 + i as f32 * 2.0)); }
    for i in 1..=30 { back_forth.push(Some(30.0 - i as f32 * 2.0)); }
    for i in 1..=150 { back_forth.push(Some(-30.0 + i as f32 * 2.0)); }

    let mut p = Pass::of(d_cup());
    p.black = Box::new(white_inside);
    p.elevation_deg = 22.0;
    p.turn = back_forth.clone();
    p.judge(&(0..0)).whole("black D-cup back-and-forth (judge)", 0.65);
    p.check("black D-cup back-and-forth (tracker)").whole("black D-cup back-and-forth (tracker)", 0.65);

    let mut p540 = Pass::of(d_cup());
    p540.still = Box::new(|_| 1e6);
    p540.black = Box::new(white_inside);
    p540.elevation_deg = 22.0;
    p540.turn = turning(270, 2.0);
    p540.judge(&(0..0)).whole("black D-cup 540 deg (no still)", 0.0);

    // Double-D cup (two opposite flat faces), off-axis square and hex cups (black outside), 2-3 turns and back-and-forth.
    let poly_cup = |n: usize, r: f32, off_x: f32| -> Shape {
        Box::new(move |p| {
            let q = p - Vec3::X * off_x;
            let side = |rad: f32| (0..n).map(|k| {
                let (s, c) = (k as f32 * std::f32::consts::TAU / n as f32).sin_cos();
                q.x * c + q.y * s - rad
            }).fold(f32::MIN, f32::max);
            side(r + 4.0).max(q.z - 60.0).max(-q.z).max(-(side(r).max(4.0 - q.z)))
        })
    };
    let outside_black = |off_x: f32| {
        Box::new(move |p: Vec3, n: Vec3| {
            let q = p - Vec3::X * off_x;
            q.truncate().dot(n.truncate()) > -0.3 * q.truncate().length()
        }) as Box<dyn Fn(Vec3, Vec3) -> bool + Sync + Send>
    };
    let cases: Vec<(&str, Shape, f32, Vec<Option<f32>>)> = vec![
        ("double-D cup 2 turns", Box::new(|p| tube(p, 80.0, 0.0, 60.0).max(p.y.abs() - 54.0).max(-(tube(p, 76.0, 4.0, 70.0).max(p.y.abs() - 50.0)))), 0.0, turning(240, 3.0)),
        ("double-D cup back-and-forth", Box::new(|p| tube(p, 80.0, 0.0, 60.0).max(p.y.abs() - 54.0).max(-(tube(p, 76.0, 4.0, 70.0).max(p.y.abs() - 50.0)))), 0.0, back_forth.clone()),
        ("off-axis black square cup 3 turns", poly_cup(4, 55.0, 12.0), 12.0, turning(360, 3.0)),
        ("off-axis black hex cup 3 turns", poly_cup(6, 60.0, 15.0), 15.0, turning(360, 3.0)),
        ("off-axis black square cup back-and-forth", poly_cup(4, 55.0, 12.0), 12.0, back_forth),
    ];
    for (name, shape, off_x, turn) in cases {
        let mut pass = Pass::of(shape);
        pass.black = outside_black(off_x);
        pass.elevation_deg = 22.0;
        pass.turn = turn;
        pass.judge(&(0..0)).whole(name, 0.6);
    }
}

#[test]
fn frames_stay_bounded_without_an_axis() {
    // 500 frames that translate without turning 10 deg: axis stays None, `frames` must not grow unboundedly.
    let mut things = super::StillThings::default();
    let pts: Vec<_> = (0..1000).map(|i| (Vec3::new(i as f32 * 0.1, 300.0, 0.0), -Vec3::Y)).collect();
    for i in 0..500usize {
        let x = if i % 2 == 0 { 0.0 } else { 6.0 };
        let pose = Transform::from_rotation_translation(Quat::IDENTITY, Vec3::new(x, -300.0, 0.0));
        things.observe(&pose, [&pts, &[]]);
    }
    assert!(things.stands[0].axis.is_none());
    assert!(things.stands[0].frames.len() <= super::MAX_FRAMES, "kept {} frames", things.stands[0].frames.len());
}

#[test]
fn retired_stands_hold_no_buffers() {
    let mut things = super::StillThings::default();
    let pts: Vec<_> = (0..200).map(|i| (Vec3::new(i as f32 * 0.5, 300.0, 0.0), -Vec3::Y)).collect();
    for stand_idx in 0..20usize {
        for in_stand in 0..10usize {
            let q = Quat::from_rotation_z(-(in_stand as f32 * 2.0).to_radians());
            let shift = Vec3::new(stand_idx as f32 * 30.0, 0.0, 0.0);
            let pose = Transform::from_rotation_translation(q, q * Vec3::new(0.0, -300.0, 0.0) + shift);
            things.observe(&pose, [&pts, &[]]);
        }
    }
    assert!(things.stands.len() >= 10, "expected >= 10 stands, got {}", things.stands.len());
    for s in &things.stands[..things.stands.len() - 3] {
        assert_eq!(s.came.capacity(), 0);
        assert_eq!(s.frames.capacity(), 0);
        assert!(s.steady.is_empty());
    }
}

/// The shown points, sorted.
fn shown(t: &Tracker) -> Vec<[i32; 3]> {
    let mut points: Vec<_> = t.fused_points().iter().map(|p| (Vec3::from(p.position) * 100.0).round().as_ivec3().to_array()).collect();
    points.sort_unstable();
    points
}

/// A tracker that stores the frames one after the other, as a capture does. `on(i)`: with the rule.
fn captured(pass: &Pass, on: impl Fn(usize) -> bool) -> Tracker {
    let mut t = Tracker::with_config(config());
    let frames: Vec<_> = (0..pass.turn.len()).into_par_iter().filter_map(|i| Some((i, pass.frame(i)?))).collect();
    for (i, (k, depth)) in frames {
        t.set_leave_out_still(on(i));
        t.current_pose = k.pose;
        let points: Vec<_> = k.points.iter().map(PackedPoint::unpack).collect();
        t.store_frame(&points, &points[..1], 0.1, 0.0, Some(&depth), true);
    }
    t.flush();
    t
}

#[test]
fn a_saved_pass_gives_what_the_capture_showed_and_undo_works() {
    let mut pass = Pass::of(cylinder(45.0, 90.0));
    pass.turn = turning(150, 2.0);
    let mut live = captured(&pass, |_| true);
    assert!(live.still_points_left_out() > 1000, "{}", live.still_points_left_out());
    let stored = |t: &Tracker| t.keyframes().iter().map(|k| Keyframe::from_data(k.to_data())).collect::<Vec<_>>();
    assert!(live.keyframes().iter().all(|k| k.leaves_out_still() && k.point_count() > 1000), "the frames keep all their points");
    let saved = Tracker::from_keyframes(config(), stored(&live));
    let all = shown(&live);
    assert_eq!(shown(&saved), all);
    // Without the last frames, and with them again.
    let from = live.keyframes()[130].id;
    let ids: Vec<u64> = live.keyframes()[130..].iter().map(|k| k.id).collect();
    let half = Tracker::from_keyframes(config(), stored(&live).into_iter().take(130).collect());
    assert!(half.still_points_left_out() > 1000);
    live.set_discarded_many(&ids.iter().map(|&id| (id, true)).collect::<Vec<_>>());
    assert_eq!(shown(&live), shown(&half));
    live.set_discarded_many(&ids.iter().map(|&id| (id, false)).collect::<Vec<_>>());
    assert_eq!(shown(&live), all);
    live.discard_from(from);
    assert_eq!(shown(&live), shown(&half));
    assert!(live.take_still_limit().is_none(), "no limit of frames that are gone");
}

#[test]
fn a_frame_without_the_rule_keeps_what_it_sees() {
    // The pass goes on with the rule switched off: what those frames show stays, the rest stays out.
    let mut pass = Pass::of(cylinder(45.0, 90.0));
    pass.turn = turning(150, 2.0);
    let off = captured(&pass, |_| false);
    assert_eq!(off.still_points_left_out(), 0);
    let mixed = captured(&pass, |i| i < 135);
    let on = captured(&pass, |_| true);
    let counts = [on.still_points_left_out(), mixed.still_points_left_out(), 0];
    assert!(counts[0] > counts[1] && counts[1] > 1000, "{counts:?}");
    assert_eq!(off.fused_points().len(), mixed.fused_points().len() + counts[1]);
}

#[test]
fn a_live_view_follows_the_limit() {
    // Poses that drift make the axis less sure, so the limit goes out again.
    let mut pass = Pass::of(cylinder(45.0, 90.0));
    pass.turn = turning(270, 2.0);
    pass.wrong = Box::new(|i| (Vec3::new(12.0, -9.0, 0.0) * (i as f32 / 180.0), 5.0 * i as f32 / 180.0));
    let frames: Vec<_> = (0..pass.turn.len()).into_par_iter().filter_map(|i| pass.frame(i)).collect();
    // What a view shows that takes the new points and the limits after every frame.
    let shown = |on: bool| {
        let mut t = Tracker::with_config(config());
        t.set_leave_out_still(on);
        let (mut view, mut limits, mut back): (Vec<Vec3>, Vec<crate::StillLimit>, usize) = Default::default();
        for (k, depth) in &frames {
            t.current_pose = k.pose;
            let points: Vec<_> = k.points.iter().map(PackedPoint::unpack).collect();
            t.store_frame(&points, &points[..1], 0.1, 0.0, Some(depth), true);
            t.flush();
            let (new, limit) = t.take_new_points_and_limit();
            let new: Vec<Vec3> = new.iter().map(|p| p.position.into()).collect();
            back += limits.last().map_or(0, |l| new.iter().filter(|p| !l.keeps(**p)).count());
            if let Some(limit) = limit {
                view.retain(|p| limit.keeps(*p));
                limits.push(limit);
            }
            view.extend(new);
        }
        (t, view, limits, back)
    };
    let (t, view, limits, back) = shown(true);
    let fused: Vec<Vec3> = t.fused_points().iter().map(|p| p.position.into()).collect();
    let missing = fused.iter().filter(|p| !view.iter().any(|q| q.distance_squared(**p) < 9.0)).count();
    // (A view keeps what is carved later, with the rule and without.)
    let last = limits.last().expect("a limit");
    let plain = shown(false).1.iter().filter(|p| last.keeps(**p)).count();
    println!("{} limits, {back} points came back, view {} and {plain} without the rule, surface {}, {missing} missing in the view", limits.len(), view.len(), fused.len());
    assert!(limits.len() > 1 && back > 1000 && t.still_points_left_out() > 1000);
    // (Right at the limit a point may be handed out on one side of it and end on the other.)
    assert!(missing * 500 < fused.len(), "{missing} points are not in the view");
    assert!(view.len() <= plain, "{} points shown, {plain} without the rule", view.len());
}

#[test]
fn live_view_matches_fused_after_burst_and_coalesced_limits() {
    use crate::fusion::{FuseJob, Fusion};
    use crate::surface::{SurfaceFilter, SurfaceModel};
    let pts: Vec<(Vec3, Vec3)> = (0..16_000).map(|i| {
        let ix = (i % 160) as f32 - 80.0;
        let iz = (i / 160) as f32 - 50.0;
        if i < 4000 {
            let a = ix * 0.02;
            (Vec3::new(40.0 * a.sin(), 330.0 - 40.0 * a.cos(), iz), Vec3::new(a.sin(), -a.cos(), 0.0))
        } else {
            let x = ix * 1.5;
            let y = 450.0 + x * 0.35;
            (Vec3::new(x, y, iz), Vec3::new(0.35, -1.0, 0.0).normalize())
        }
    }).collect();
    // Extra ring of surfels in the (L1, L2] annulus (~109.5..112 mm) that L1 hides and L2 widens back over.
    let mut pts_band = pts.clone();
    for k in 0..400 {
        let a = (k as f32 / 400.0) * std::f32::consts::TAU;
        for &r in &[109.5f32, 110.5, 111.5, 112.0] {
            pts_band.push((Vec3::new(r * a.cos(), 330.0 + r * a.sin(), 0.0), Vec3::Z));
        }
    }
    let make_job = |i: usize, drift: Vec3, with_band: bool| {
        let q = Quat::from_rotation_z(-(i as f32 * 2.0).to_radians());
        let pose = Transform::from_rotation_translation(q, q * Vec3::new(0.0, -330.0, 0.0) + drift);
        FuseJob {
            frame: Some(i as u64),
            pose,
            points: if with_band { pts_band.clone() } else { pts.clone() },
            fill: Vec::new(),
            later: None,
            view: None,
            leave_out_still: true,
            carve_margin_mm: 1.0,
            carve_margin_per_mm: 0.0,
        }
    };
    let quant = |p: Vec3| (p * 10.0).round().as_ivec3().to_array();
    let poll = |fusion: &Fusion, view: &mut Vec<Vec3>| -> bool {
        let (new, lim) = fusion.take_new_with_limit();
        let had = lim.is_some();
        if let Some(lim) = lim {
            view.retain(|p| lim.keeps(*p));
        }
        view.extend(new.into_iter().map(|p| Vec3::from(p.position)));
        had
    };

    // 1. Burst under backlog (JOBS_PER_REFRESH skips intermediate refreshes): no points lost or duplicated.
    {
        let mut filter = SurfaceFilter::default();
        filter.enabled = false;
        let fusion = Fusion::new(SurfaceModel::new(1.5, filter));
        let mut view = Vec::new();
        for i in 0..122 {
            fusion.submit(make_job(i, Vec3::ZERO, i == 10));
            fusion.flush();
            assert!(!poll(&fusion, &mut view));
        }
        for i in 122..138 {
            let drift = if i > 123 { Vec3::new(5.5, -4.0, 0.0) } else { Vec3::ZERO };
            fusion.submit(make_job(i, drift, false));
        }
        let t0 = std::time::Instant::now();
        while t0.elapsed() < std::time::Duration::from_millis(250) {
            poll(&fusion, &mut view);
            std::thread::yield_now();
        }
        fusion.flush();
        poll(&fusion, &mut view);
        let fused_pts: Vec<Vec3> = fusion.lock().points().into_iter().map(|p| Vec3::from(p.position)).collect();
        let mut fused: Vec<_> = fused_pts.iter().map(|&p| quant(p)).collect();
        let mut got: Vec<_> = view.iter().map(|&p| quant(p)).collect();
        fused.sort_unstable();
        got.sort_unstable();
        let mut uniq = std::collections::HashSet::new();
        let dupes = got.iter().filter(|&&k| !uniq.insert(k)).count();
        let mut view_grid = std::collections::HashSet::new();
        for &p in &view {
            let k = (p / 1.0).floor().as_ivec3().to_array();
            for dx in -1..=1 { for dy in -1..=1 { for dz in -1..=1 {
                view_grid.insert([k[0]+dx, k[1]+dy, k[2]+dz]);
            }}}
        }
        let far_missing: Vec<Vec3> = fused_pts.iter().copied().filter(|&p| !view_grid.contains(&(p / 1.0).floor().as_ivec3().to_array())).collect();
        // Every point of `pts_band` (at z = 0, r = 109.5..112.0) that is in `fused` MUST be in `view`,
        // and `view` must have 0 duplicates!
        let band_fused: Vec<_> = fused_pts.iter().copied().filter(|p| p.z.abs() < 0.01 && (109.0..113.0).contains(&p.truncate().length())).collect();
        let band_missing = band_fused.iter().filter(|&&p| !view_grid.contains(&(p / 1.0).floor().as_ivec3().to_array())).count();
        println!("BURST: view={}, fused={}, dupes={dupes}, band_fused={}, band_missing={band_missing}, far_missing={}", got.len(), fused.len(), band_fused.len(), far_missing.len());
        assert_eq!(dupes, 0, "burst: {dupes} duplicate points in live view");
        assert!(band_fused.len() > 200, "expected band surfels in (L1, L2], got {}", band_fused.len());
        assert_eq!(band_missing, 0, "burst: {band_missing} band surfels missing from live view");
    }

    // 2. Two limits (L1 tight -> refresh -> L2 wide -> refresh) between two polls: zero duplicates, zero band missing!
    {
        let mut filter = SurfaceFilter::default();
        filter.enabled = false;
        let fusion = Fusion::new(SurfaceModel::new(1.5, filter));
        let mut view = Vec::new();
        for i in 0..122 {
            fusion.submit(make_job(i, Vec3::ZERO, i == 10));
            fusion.flush();
            assert!(!poll(&fusion, &mut view));
        }
        // Flush each frame (so refresh runs on BOTH L1 and L2) without polling until frame 145!
        for i in 122..145 {
            let drift = if i > 125 { Vec3::new(5.5, -4.0, 0.0) } else { Vec3::ZERO };
            fusion.submit(make_job(i, drift, false));
            fusion.flush();
        }
        assert!(poll(&fusion, &mut view), "expected combined limit");
        let fused_pts: Vec<Vec3> = fusion.lock().points().into_iter().map(|p| Vec3::from(p.position)).collect();
        let mut uniq = std::collections::HashSet::new();
        let dupes = view.iter().filter(|&&p| !uniq.insert(quant(p))).count();
        let mut view_grid = std::collections::HashSet::new();
        for &p in &view {
            let k = (p / 1.0).floor().as_ivec3().to_array();
            for dx in -1..=1 { for dy in -1..=1 { for dz in -1..=1 {
                view_grid.insert([k[0]+dx, k[1]+dy, k[2]+dz]);
            }}}
        }
        let band_fused: Vec<_> = fused_pts.iter().copied().filter(|p| p.z.abs() < 0.01 && (109.0..113.0).contains(&p.truncate().length())).collect();
        let band_missing = band_fused.iter().filter(|&&p| !view_grid.contains(&(p / 1.0).floor().as_ivec3().to_array())).count();
        println!("COALESCED: view={}, fused={}, dupes={dupes}, band_fused={}, band_missing={band_missing}", view.len(), fused_pts.len(), band_fused.len());
        assert_eq!(dupes, 0, "coalesced: {dupes} duplicate points in live view");
        assert!(band_fused.len() > 200, "expected band surfels in (L1, L2], got {}", band_fused.len());
        assert_eq!(band_missing, 0, "coalesced: {band_missing} band surfels missing from live view");
    }

    // 3. Drifting full Pass under fusion backlog (previously produced ~16,000 exact duplicate points
    //    when limits coalesced between polls).
    {
        let mut pass = Pass::of(cylinder(45.0, 90.0));
        pass.turn = turning(270, 2.0);
        pass.wrong = Box::new(|i| (Vec3::new(12.0, -9.0, 0.0) * (i as f32 / 180.0), 5.0 * i as f32 / 180.0));
        let frames: Vec<_> = (0..pass.turn.len()).into_par_iter().filter_map(|i| pass.frame(i)).collect();
        let mut t = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, ..Default::default() });
        t.set_leave_out_still(true);
        let mut view: Vec<Vec3> = Vec::new();
        for (idx, (k, depth)) in frames.iter().enumerate() {
            t.current_pose = k.pose;
            let pts: Vec<_> = k.points.iter().map(PackedPoint::unpack).collect();
            t.store_frame(&pts, &pts[..1], 0.1, 0.0, Some(depth), true);
            let (new, lim) = t.take_new_points_and_limit();
            if let Some(lim) = lim {
                view.retain(|p| lim.keeps(*p));
            }
            view.extend(new.into_iter().map(|p| Vec3::from(p.position)));
            if idx % 20 == 19 {
                std::thread::sleep(std::time::Duration::from_millis(5));
            }
        }
        t.flush();
        let (new, lim) = t.take_new_points_and_limit();
        if let Some(lim) = lim {
            view.retain(|p| lim.keeps(*p));
        }
        view.extend(new.into_iter().map(|p| Vec3::from(p.position)));
        let mut uniq = std::collections::HashSet::new();
        let dupes = view.iter().filter(|&&p| !uniq.insert((p * 100.0).round().as_ivec3().to_array())).count();
        println!("DRIFT_BACKLOG: view={}, dupes={dupes}", view.len());
        // (At most a handful of surfels whose averaged position moved across the limit edge after report.)
        assert!(dupes < 20, "drift backlog: {dupes} duplicate points in live view");
    }
}

#[test]
fn a_shifted_axis_never_leaves_surfels_stuck_hidden() {
    use crate::surface::{SurfaceFilter, SurfaceModel};
    let pts: Vec<(Vec3, Vec3)> = (0..6000).map(|i| {
        let ix = (i % 100) as f32 - 50.0;
        let iz = (i / 100) as f32 - 30.0;
        if i < 2000 {
            let a = ix * 0.03;
            (Vec3::new(40.0 * a.sin(), 330.0 - 40.0 * a.cos(), iz * 1.5), Vec3::new(a.sin(), -a.cos(), 0.0))
        } else {
            let x = ix * 2.0;
            let y = 450.0 + x * 0.35;
            (Vec3::new(x, y, iz * 1.5), Vec3::new(0.35, -1.0, 0.0).normalize())
        }
    }).collect();
    let mut filter = SurfaceFilter::default();
    filter.enabled = false;
    let mut model = SurfaceModel::new(0.2, filter);
    let mut got_l1 = false;
    for i in 0..400usize {
        let q = Quat::from_rotation_z(-(i as f32 * 2.0).to_radians());
        let (tilt, drift) = if got_l1 {
            (Quat::from_rotation_y(2.5f32.to_radians()), Vec3::new(7.5, 0.0, 0.0))
        } else {
            (Quat::IDENTITY, Vec3::ZERO)
        };
        let pose = Transform::from_rotation_translation((q * tilt).normalize(), q * Vec3::new(0.0, -330.0, 0.0) + drift);
        model.next_frame(true, &pose, [&pts, &[]]);
        if i == 10 {
            for k in 0..160 {
                let x = 100.0 + k as f32 * 0.25;
                model.insert(Vec3::new(x, 0.0, 0.0), Vec3::X, 1.0);
                model.insert(Vec3::new(x, 0.0, -35.0), Vec3::X, 1.0);
                model.insert(Vec3::new(x, 0.0, 35.0), Vec3::X, 1.0);
            }
        }
        model.refresh();
        got_l1 |= model.left_out() > 0;
    }
    assert!(got_l1);
    let (shown_before, left_before) = (model.len(), model.left_out());
    // Force a full re-evaluation: every coarse cell must already be consistent with the latest limit.
    model.set_min_view_spread_mm(1e-9);
    model.set_min_view_spread_mm(0.0);
    assert_eq!((model.len(), model.left_out()), (shown_before, left_before));
}

#[test]
fn stale_limit_is_cleared_when_stands_mix() {
    let mut pass = Pass::of(cylinder(45.0, 90.0));
    pass.turn = turning(150, 2.0);
    let frames: Vec<_> = (0..pass.turn.len()).into_par_iter().filter_map(|i| pass.frame(i)).collect();
    let mut t = Tracker::with_config(config());
    t.set_leave_out_still(true);
    for (k, depth) in &frames[..130] {
        t.current_pose = k.pose;
        let pts: Vec<_> = k.points.iter().map(PackedPoint::unpack).collect();
        t.store_frame(&pts, &pts[..1], 0.1, 0.0, Some(depth), true);
    }
    // Leave the pending limit untaken (as when Stop drains via fused_points()), then continue with
    // the rule switched off: stands_mixed becomes true and must clear the stale limit.
    let _stopped = t.fused_points();
    t.set_leave_out_still(false);
    let (k, depth) = &frames[130];
    t.current_pose = k.pose;
    let pts: Vec<_> = k.points.iter().map(PackedPoint::unpack).collect();
    t.store_frame(&pts, &pts[..1], 0.1, 0.0, Some(depth), true);
    t.flush();
    assert!(t.take_still_limit().is_none(), "stale limit must be cleared when stands mix");
}

/// Parts that a rule for less than a whole turn may take for something that stands there: pieces of a bowl of
/// which only the white inside is seen, and arms.
fn risky() -> Vec<(&'static str, f32, Shape)> {
    fn piece(half_deg: f32) -> Shape {
        Box::new(move |p| {
            let off = (p.y.atan2(p.x).to_degrees().abs() - half_deg).max(0.0).to_radians().min(1.5).sin() * p.truncate().length();
            cup(p, 110.0, 30.0).max(off).min(slab(p, [35.0, 0.0, 15.0], [12.0, 12.0, 15.0], 0.0))
        })
    }
    let mut all = vec![
        ("black dish piece of 40", 110.0, piece(20.0)),
        ("black dish piece of 70", 110.0, piece(35.0)),
        ("black dish piece of 100", 110.0, piece(50.0)),
        ("black dish piece of 140", 110.0, piece(70.0)),
        ("black dish piece of 180", 110.0, piece(90.0)),
        ("black dish piece of 230", 110.0, piece(115.0)),
        ("black dish piece of 300", 110.0, piece(150.0)),
        // Not quite round about the axis.
        ("black dish 4 mm off the centre", 114.0, Box::new(|p| cup(p - Vec3::X * 4.0, 110.0, 30.0).min(slab(p, [35.0, 0.0, 15.0], [12.0, 12.0, 15.0], 0.0)))),
        ("black oval dish", 116.0, Box::new(|p| (0.9 * cup(p * Vec3::new(0.95, 1.05, 1.0), 110.0, 30.0)).min(slab(p, [35.0, 0.0, 15.0], [12.0, 12.0, 15.0], 0.0)))),
        ("oval cup", 63.0, Box::new(|p| 0.9 * cup(p * Vec3::new(0.95, 1.05, 1.0), 60.0, 70.0))),
        ("tilted dish", 112.0, Box::new(|p| cup(Quat::from_rotation_x(0.06) * p, 110.0, 30.0))),
    ];
    all.extend(parts().into_iter().filter(|p| ["one long thin arm", "half a shell", "overhanging plate", "black dish, white inside, with a knob"].contains(&p.0)));
    all
}

/// Parts with ribs and teeth: their visible sides have normals along the turn.
fn ribbed() -> Vec<(&'static str, f32, Shape)> {
    fn toothed(p: Vec3, r: f32, deep: f32, n: f32, lo: f32, hi: f32, saw: bool) -> f32 {
        let a = p.y.atan2(p.x) * n / std::f32::consts::TAU;
        let x = a - a.floor();
        let wave = if saw { x } else { (4.0 * (0.5 - (x - 0.5).abs()) - 0.5).clamp(0.0, 1.0) };
        0.5 * tube(p, r - deep + deep * wave, lo, hi)
    }
    vec![
        ("gear of 24", 60.0, Box::new(|p| toothed(p, 60.0, 6.0, 24.0, 0.0, 30.0, false))),
        ("wide gear of 40", 115.0, Box::new(|p| toothed(p, 115.0, 5.0, 40.0, 0.0, 20.0, false))),
        ("saw wheel of 36", 100.0, Box::new(|p| toothed(p, 100.0, 6.0, 36.0, 0.0, 25.0, true))),
        ("fluted vase", 50.0, Box::new(|p| toothed(p, 50.0, 3.0, 16.0, 0.0, 100.0, false))),
        ("black ribbed dish", 110.0, Box::new(|p| (cup(p, 110.0, 35.0).max(-toothed(p, 106.0, 5.0, 36.0, 4.0, 60.0, false))).min(slab(p, [35.0, 0.0, 15.0], [12.0, 12.0, 15.0], 0.0)))),
        ("black saw dish", 110.0, Box::new(|p| (cup(p, 110.0, 35.0).max(-toothed(p, 106.0, 5.0, 36.0, 4.0, 60.0, true))).min(slab(p, [35.0, 0.0, 15.0], [12.0, 12.0, 15.0], 0.0)))),
        ("black twelve-sided dish", 110.0, Box::new(|p| {
            let side = |r: f32| (0..12).map(|k| (k as f32 * std::f32::consts::TAU / 12.0).sin_cos()).map(|(s, c)| p.x * c + p.y * s - r).fold(f32::MIN, f32::max);
            side(105.0).max(p.z - 35.0).max(-p.z).max(-(side(101.0).max(4.0 - p.z))).min(slab(p, [35.0, 0.0, 15.0], [12.0, 12.0, 15.0], 0.0))
        })),
        ("paddle", 180.0, Box::new(|p| tube(p, 20.0, 0.0, 70.0).min(slab(p, [90.0, 0.0, 66.0], [90.0, 25.0, 4.0], 0.0)))),
        ("blade", 180.0, Box::new(|p| tube(p, 20.0, 0.0, 70.0).min(slab(p, [90.0, 0.0, 66.0], [90.0, 3.0, 14.0], 0.0)))),
        ("ring of posts", 100.0, Box::new(|p| {
            let k = (p.y.atan2(p.x) * 30.0 / std::f32::consts::TAU).round() * std::f32::consts::TAU / 30.0;
            tube(p - Vec3::new(95.0 * k.cos(), 95.0 * k.sin(), 0.0), 5.0, 0.0, 50.0).min(tube(p, 100.0, -4.0, 0.0))
        })),
    ]
}

/// Any number gives a pass: a part, what stands around it, how far it turns, how it is seen and what is wrong with its poses.
struct MadeUp {
    name: String,
    pass: Pass,
    /// Frames that are off by far, which show the part at a wrong place.
    off: std::ops::Range<usize>,
}

fn made_up(n: u64) -> MadeUp {
    let mut state = 0x9E37_79B9_7F4A_7C15 ^ (n + 1).wrapping_mul(0xD1B5_4A32_D192_ED03);
    let mut dice = |k: usize| {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        (state >> 20) as usize % k
    };
    let mut all = parts();
    all.extend(risky());
    all.extend(ribbed());
    let (name, reach, part) = all.swap_remove(dice(all.len()));
    let mut pass = Pass::of(part);
    if name.starts_with("black") {
        pass.black = Box::new(white_inside);
    } else if dice(6) == 0 {
        pass.black = Box::new(|p, _| p.y > 0.0);
    }
    let clear = [130.0, 145.0, reach + 6.0, reach + 12.0, reach + 30.0][dice(5)].max(reach + 6.0);
    let (a, b, z) = (dice(100) as f32 / 100.0 - 0.5, dice(100) as f32 / 100.0, dice(40) as f32);
    let around = dice(6);
    pass.still = match around {
        0 | 1 => room(clear),
        // A wall, a post, a box; the last under what reaches far out.
        2 => Box::new(move |p| slab(p, [60.0 * a, clear + 12.0, 55.0], [200.0, 6.0, 90.0], 0.0)),
        3 => Box::new(move |p| tube(p - (clear + 13.0) * Vec3::new(a.sin(), a.cos(), 0.0), 13.0, -8.0, 60.0 + z)),
        4 => Box::new(move |p| slab(p, [clear * a, clear + 25.0, 20.0 + z], [30.0 + 30.0 * b, 25.0, 20.0 + z], 0.0)),
        _ if reach > 150.0 => Box::new(move |p| slab(p, [80.0 * a, 150.0, 0.0], [70.0, 25.0, 46.0 + 5.0 * b], 0.0)),
        _ => Box::new(move |p| slab(p, [80.0 * a, clear + 30.0, 0.0], [70.0, 25.0, 40.0 + z], 0.0)),
    };
    pass.projector_mm = [0.0, 0.0, 120.0, 60.0][dice(4)];
    let step = [1.5, 2.0, 3.0, 4.0][dice(4)];
    let turned = [235.0, 250.0, 270.0, 300.0, 340.0, 380.0, 540.0, 800.0][dice(8)];
    let start = dice(360) as f32;
    let frames = (turned / step) as usize + 1;
    pass.turn = (0..frames).map(|i| Some(start + i as f32 * step)).collect();
    pass.distance_mm = [330.0, 310.0, 360.0][dice(3)];
    pass.elevation_deg = [18.0, 30.0, 8.0, 40.0][dice(4)];
    let error = dice(5);
    let from = dice(frames);
    let off = if error == 4 { from..from + (30.0 / step) as usize + dice(10) } else { 0..0 };
    let slip = off.clone();
    pass.wrong = Box::new(move |i| {
        let t = i as f32 * step / 360.0;
        match error {
            // Drift per turn: 5 mm and 2 degrees, 6.5 mm and 4 degrees; the axis wanders by 3 mm; a slip of 28 degrees.
            1 => (Vec3::new(4.0, -3.0, 0.0) * t, 2.0 * t),
            2 => (Vec3::new(-5.0, 4.0, 1.0) * t, 4.0 * t),
            3 => (Vec3::new(3.0 * (t * 9.0).sin(), 3.0 * (t * 7.0).cos(), 0.0), 1.5 * (t * 11.0).sin()),
            4 if slip.contains(&i) => (Vec3::ZERO, 28.0),
            _ => (Vec3::ZERO, 0.0),
        }
    });
    let name = format!("{n}: {name}; around {around} from {clear:.0}; {turned:.0} degrees by {step} from {start}; error {error}; projector {:.0}; {:.0} mm, {:.0} up", pass.projector_mm, pass.distance_mm, pass.elevation_deg);
    MadeUp { name, pass, off }
}

/// Like [`made_up`], extended with shapes and motions from the second review: black-outside parts
/// shifted 5 to 25 mm off the axis, D and double-D shapes, black square/hex cups, a scanner raised
/// or lowered along the axis, and turning back and forth.
fn made_up_extended(n: u64) -> MadeUp {
    let mut state = 0x9E37_79B9_7F4A_7C15 ^ (n + 1).wrapping_mul(0xD1B5_4A32_D192_ED03);
    let mut dice = |k: usize| {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        (state >> 20) as usize % k
    };
    let off_mm = (5 + dice(21)) as f32; // 5 to 25 mm off the axis
    let outside_black = move |p: Vec3, n: Vec3| {
        let q = p - Vec3::X * off_mm;
        q.truncate().dot(n.truncate()) > -0.3 * q.truncate().length()
    };
    let mut all = parts();
    all.extend(risky());
    all.extend(ribbed());
    let poly_cup = |sides: usize, r: f32, off_x: f32| -> Shape {
        Box::new(move |p| {
            let q = p - Vec3::X * off_x;
            let side = |rad: f32| (0..sides).map(|k| {
                let (s, c) = (k as f32 * std::f32::consts::TAU / sides as f32).sin_cos();
                q.x * c + q.y * s - rad
            }).fold(f32::MIN, f32::max);
            side(r + 4.0).max(q.z - 60.0).max(-q.z).max(-(side(r).max(4.0 - q.z)))
        })
    };
    // Add extra hard cases (weighted so roughly half of extended passes exercise the new categories).
    let extra: Vec<(&'static str, f32, Shape)> = vec![
        ("black-all off-axis mug", 60.0 + off_mm, Box::new(move |p| cup(p - Vec3::X * off_mm, 60.0, 70.0))),
        ("black-all off-axis cyl", 56.0 + off_mm, Box::new(move |p| { let q = p - Vec3::X * off_mm; tube(q, 56.0, 0.0, 70.0).max(-tube(q, 52.0, -5.0, 75.0)) })),
        ("black-all off-axis dish", 105.0 + off_mm, Box::new(move |p| cup(p - Vec3::X * off_mm, 105.0, 35.0))),
        ("black-all off-axis square cup", 85.0 + off_mm, poly_cup(4, 55.0, off_mm)),
        ("black-all off-axis hex cup", 75.0 + off_mm, poly_cup(6, 60.0, off_mm)),
        ("black-all D-cup", 80.0, Box::new(|p| tube(p, 80.0, 0.0, 60.0).max(p.y - 54.0).max(-(tube(p, 76.0, 4.0, 70.0).max(p.y - 50.0))))),
        ("black-all double-D cup", 80.0, Box::new(|p| tube(p, 80.0, 0.0, 60.0).max(p.y.abs() - 54.0).max(-(tube(p, 76.0, 4.0, 70.0).max(p.y.abs() - 50.0))))),
        ("black-all off-axis D-cup", 80.0 + off_mm, Box::new(move |p| { let q = p - Vec3::X * off_mm; tube(q, 80.0, 0.0, 60.0).max(q.y - 54.0).max(-(tube(q, 76.0, 4.0, 70.0).max(q.y - 50.0))) })),
        ("white D-cup", 80.0, Box::new(|p| tube(p, 80.0, 0.0, 60.0).max(p.y - 54.0).max(-(tube(p, 76.0, 4.0, 70.0).max(p.y - 50.0))))),
        ("white wide base under shelf", 115.0, Box::new(|p| tube(p, 115.0, 0.0, 25.0).min(tube(p, 22.0, 25.0, 95.0)))),
    ];
    let (name, reach, part) = if dice(2) == 0 {
        let mut extra = extra;
        extra.swap_remove(dice(extra.len()))
    } else {
        all.swap_remove(dice(all.len()))
    };
    let mut pass = Pass::of(part);
    if name.starts_with("black-all") {
        if name.contains("off-axis") {
            pass.black = Box::new(outside_black);
        } else {
            pass.black = Box::new(white_inside);
        }
    } else if name.starts_with("black") {
        pass.black = Box::new(white_inside);
    } else if dice(6) == 0 {
        pass.black = Box::new(|p, _| p.y > 0.0);
    }
    let clear = [130.0, 145.0, reach + 6.0, reach + 12.0, reach + 30.0][dice(5)].max(reach + 6.0);
    let (a, b, z) = (dice(100) as f32 / 100.0 - 0.5, dice(100) as f32 / 100.0, dice(40) as f32);
    let around = dice(7);
    pass.still = match around {
        0 | 1 => room(clear),
        2 => Box::new(move |p| slab(p, [60.0 * a, clear + 12.0, 55.0], [200.0, 6.0, 90.0], 0.0)),
        3 => Box::new(move |p| tube(p - (clear + 13.0) * Vec3::new(a.sin(), a.cos(), 0.0), 13.0, -8.0, 60.0 + z)),
        4 => Box::new(move |p| slab(p, [clear * a, clear + 25.0, 20.0 + z], [30.0 + 30.0 * b, 25.0, 20.0 + z], 0.0)),
        5 if name.contains("under shelf") => {
            let r = room(clear);
            Box::new(move |p| r(p).min(slab(p, [10.0, 85.0, 50.0], [50.0, 8.0, 15.0], 0.0)))
        }
        _ if reach > 150.0 => Box::new(move |p| slab(p, [80.0 * a, 150.0, 0.0], [70.0, 25.0, 46.0 + 5.0 * b], 0.0)),
        _ => Box::new(move |p| slab(p, [80.0 * a, clear + 30.0, 0.0], [70.0, 25.0, 40.0 + z], 0.0)),
    };
    pass.projector_mm = [0.0, 0.0, 120.0, 60.0][dice(4)];
    let step = [1.5, 2.0, 3.0, 4.0][dice(4)];
    let turned = [235.0, 250.0, 270.0, 300.0, 340.0, 380.0, 540.0, 800.0][dice(8)];
    let start = dice(360) as f32;
    let back_and_forth = dice(4) == 0;
    pass.turn = if back_and_forth {
        // Forward 60 deg, back 60 deg across the same stretch, then forward `turned`.
        let rev = (60.0 / step) as usize;
        let fwd = (turned / step) as usize;
        let mut t = Vec::with_capacity(2 * rev + fwd + 1);
        for i in 0..=rev { t.push(Some(start + i as f32 * step)); }
        for i in 1..=rev { t.push(Some(start + (rev - i) as f32 * step)); }
        for i in 1..=fwd { t.push(Some(start + i as f32 * step)); }
        t
    } else {
        let frames = (turned / step) as usize + 1;
        (0..frames).map(|i| Some(start + i as f32 * step)).collect()
    };
    let frames = pass.turn.len();
    pass.distance_mm = [330.0, 310.0, 360.0][dice(3)];
    pass.elevation_deg = [18.0, 30.0, 8.0, 40.0][dice(4)];
    let lift = dice(4) == 0;
    let lift_at = frames / 3 + dice((frames / 3).max(1));
    let lift_dz = if dice(2) == 0 { 1.0 } else { -1.0 } * [30.0, 50.0, 65.0][dice(3)];
    if lift {
        pass.scanner = Box::new(move |i| (Vec3::new(0.0, 0.0, if i < lift_at { 0.0 } else { lift_dz }), 0.0));
    }
    let error = dice(5);
    let from = dice(frames);
    let off = if error == 4 { from..from + (30.0 / step) as usize + dice(10) } else { 0..0 };
    let slip = off.clone();
    pass.wrong = Box::new(move |i| {
        let t = i as f32 * step / 360.0;
        match error {
            1 => (Vec3::new(4.0, -3.0, 0.0) * t, 2.0 * t),
            2 => (Vec3::new(-5.0, 4.0, 1.0) * t, 4.0 * t),
            3 => (Vec3::new(3.0 * (t * 9.0).sin(), 3.0 * (t * 7.0).cos(), 0.0), 1.5 * (t * 11.0).sin()),
            4 if slip.contains(&i) => (Vec3::ZERO, 28.0),
            _ => (Vec3::ZERO, 0.0),
        }
    });
    let name = format!(
        "{n}: {name} (off {off_mm:.0}); around {around} from {clear:.0}; {turned:.0} deg by {step} from {start}{}; lift {}; err {error}; proj {:.0}",
        if back_and_forth { " back+forth" } else { "" },
        if lift { format!("{lift_dz:+.0}@{lift_at}") } else { "0".into() },
        pass.projector_mm
    );
    MadeUp { name, pass, off }
}

/// Judges the passes with these numbers: (name, turn, what is left).
fn judged(numbers: impl IntoParallelIterator<Item = u64>, gen: impl Fn(u64) -> MadeUp + Sync) -> Vec<(String, f32, Seen)> {
    let mut all: Vec<_> = numbers.into_par_iter().map(|n| {
        let made = gen(n);
        let span = {
            let mut lo = f32::MAX;
            let mut hi = f32::MIN;
            for &t in made.pass.turn.iter().flatten() {
                lo = lo.min(t);
                hi = hi.max(t);
            }
            hi - lo
        };
        (made.pass.judge(&made.off), span, made.name)
    }).map(|(n, turned, name)| (name, turned, n)).collect();
    all.sort_by_key(|p| std::cmp::Reverse(p.2.part_lost));
    all
}

fn share_gone(all: &[(String, f32, Seen)], turned: std::ops::Range<f32>) -> f32 {
    let of: Vec<f32> = all.iter().filter(|p| p.2.room > 500 && turned.contains(&p.1)).map(|p| p.2.room_gone).collect();
    of.iter().sum::<f32>() / of.len().max(1) as f32
}

#[test]
fn made_up_passes_lose_nothing_of_the_part() {
    // Each of these loses something of the part when one of the rule's safeguards is taken out (or more than one).
    let hard = [18, 31, 40, 76, 79, 180, 324, 333, 423, 444, 445, 470, 522, 1498, 2000, 2038, 2077, 2100, 2136, 2139, 2154, 2155, 2179, 2431, 2736, 2986];
    let all = judged(hard, made_up);
    all.iter().for_each(|(name, _, seen)| seen.whole(name, 0.0));
    let gone = share_gone(&all, 245.0..1e9);
    assert!(gone > 0.5, "{gone:.2} of what stands around goes");
    // Extended hard seeds (off-axis black hex cup with 28-deg slip): failed without `seen >= 7` bins.
    for (name, _, seen) in judged([50007, 50883], made_up_extended) {
        seen.whole(&name, 0.5);
    }
}

/// Hundreds of them (minutes): `STILL_FROM=0 STILL_COUNT=480 cargo test --release -p scancraft-slam -- --ignored --nocapture many_made_up`
#[test]
#[ignore = "takes minutes"]
fn many_made_up_passes() {
    let get = |k: &str, d: u64| std::env::var(k).ok().and_then(|v| v.parse().ok()).unwrap_or(d);
    let from = get("STILL_FROM", 1000);
    let orig = get("STILL_ORIG", 0) != 0;
    let all = if orig {
        judged(from..from + get("STILL_COUNT", 480), made_up)
    } else {
        judged(from..from + get("STILL_COUNT", 480), made_up_extended)
    };
    let hurt = all.iter().filter(|p| p.2.part_lost > 0).count();
    all.iter().take(hurt.min(20)).for_each(|(name, _, n)| println!("MANY {:.2} % of the part ({} of {}) gone in {name}", 100.0 * n.part_lost as f32 / n.part as f32, n.part_lost, n.part));
    let share = |from: f32, to: f32| 100.0 * share_gone(&all, from..to);
    println!("MANY {hurt} of {} passes lose points of the part; of what stands around go {:.0} % up to 260 degrees, {:.0} % up to 350, {:.0} % above", all.len(), share(0.0, 260.0), share(260.0, 350.0), share(350.0, 1e9));
    assert_eq!(hurt, 0, "{hurt} passes lost part points");
}

/// What the pass says about the depth window, through a whole tracker as a capture runs it
/// (`Tracker::part_window`): the last value after every frame was stored, and how many frames
/// in it said something.
fn window_of(pass: &Pass, near: f32, far: f32) -> (Vec<crate::PartWindow>, usize) {
    let frames: Vec<_> = (0..pass.turn.len()).into_par_iter().filter_map(|i| pass.frame(i)).collect();
    let mut t = Tracker::with_config(config());
    t.set_leave_out_still(true);
    let (mut all, mut said) = (Vec::new(), 0);
    for (k, depth) in &frames {
        t.current_pose = k.pose;
        let points: Vec<_> = k.points.iter().map(PackedPoint::unpack).collect();
        t.store_frame(&points, &points[..1], 0.1, 0.0, Some(depth), true);
        t.flush();
        let Some(w) = t.part_window() else { continue };
        if !matches!(w.verdict(near, far), crate::WindowVerdict::Fits) {
            said += 1;
        }
        if all.last() != Some(&w) {
            all.push(w);
        }
    }
    (all, said)
}
#[test]
fn a_part_too_near_says_how_far_to_move_the_scanner() {
    // The axis 248 mm from the scanner, a part reaching 95 mm out: its near side comes to about
    // 144 mm, far below the 200 mm the mode measures from (open-issues 4.29, the real case).
    let mut pass = Pass::of(cylinder(95.0, 40.0));
    pass.distance_mm = 260.0;
    let (all, _) = window_of(&pass, 200.0, 600.0);
    let w = all.last().expect("the pass says something about the window");
    println!("too near: {w:?} -> {:?}", w.verdict(200.0, 600.0));
    let near = nearest_depth(&pass, 95.0, 40.0);
    assert!((w.near_mm - near).abs() < 8.0, "{w:?}, it comes as near as {near:.0} mm");
    match w.verdict(200.0, 600.0) {
        crate::WindowVerdict::MoveBack { cm } => assert!((5..=8).contains(&cm), "move {cm} cm back"),
        v => panic!("{v:?}"),
    }
    // The near side is beyond the limit, so no frame ever measured it: the reach says it anyway.
}

#[test]
fn a_part_too_far_says_how_far_to_move_the_scanner() {
    let mut pass = Pass::of(cylinder(95.0, 40.0));
    pass.distance_mm = 560.0;
    let (all, _) = window_of(&pass, 200.0, 600.0);
    let w = all.last().expect("the pass says something about the window");
    println!("too far: {w:?} -> {:?}", w.verdict(200.0, 600.0));
    match w.verdict(200.0, 600.0) {
        crate::WindowVerdict::MoveNearer { cm } => assert!((4..=8).contains(&cm), "move {cm} cm nearer"),
        v => panic!("{v:?}"),
    }
}

#[test]
fn a_part_that_fits_the_window_says_nothing() {
    // The good recordings: the axis 305-313 mm from the scanner, the part at most 86 mm out,
    // ten passes without a lost frame (open-issues 4.29). Nothing may be said.
    for (distance, elevation) in [(323.0, 19.0), (311.0, 11.0), (330.0, 18.0)] {
        let mut pass = Pass::of(cylinder(86.0, 70.0));
        pass.distance_mm = distance;
        pass.elevation_deg = elevation;
        let (all, said) = window_of(&pass, 200.0, 600.0);
        println!("scanner {:.0} mm away: {:?}", distance, all.last());
        assert_eq!(said, 0, "{:?} in {all:?}", all.last().map(|w| w.verdict(200.0, 600.0)));
    }
}

#[test]
fn a_desk_under_a_small_part_is_not_taken_for_its_edge() {
    // A tube of 40 mm on a desk that is seen all round it: the part fits, and the desk that comes nearer than the mode
    // measures from is no reason to move the scanner.
    let desk = || -> Shape { Box::new(|p| slab(p, [0.0, 0.0, -5.0], [400.0, 400.0, 5.0], 0.0)) };
    for (part, distance, elevation) in [(40.0, 285.0, 10.0), (40.0, 285.0, 25.0), (60.0, 300.0, 15.0)] {
        for round in [true, false] {
            let mut pass = Pass::of(if round { cylinder(part, 70.0) } else { Box::new(move |p| slab(p, [0.0, 0.0, 35.0], [part * 0.7, part * 0.7, 35.0], 0.0)) });
            pass.still = desk();
            pass.distance_mm = distance;
            pass.elevation_deg = elevation;
            let (all, said) = window_of(&pass, 200.0, 600.0);
            println!("on a desk, {part} mm, round {round}, {distance:.0} mm away, {elevation} degrees up: {said} frames say something, {:?}", all.last());
            assert_eq!(said, 0, "{:?}", all.last().map(|w| w.verdict(200.0, 600.0)));
        }
    }
    // A part that is too near still says so with the desk around it.
    let mut pass = Pass::of(slab_shape(60.0));
    pass.still = desk();
    pass.distance_mm = 250.0;
    pass.elevation_deg = 20.0;
    let (all, said) = window_of(&pass, 200.0, 600.0);
    println!("too near on a desk: {said} frames say something, {:?}", all.last());
    assert!(matches!(all.last().unwrap().verdict(200.0, 600.0), crate::WindowVerdict::MoveBack { .. }));
}

#[test]
fn a_part_off_the_axis_is_judged_by_its_reach_not_its_centre() {
    // A tube of 30 mm whose centre stands 46 mm off the axis: it reaches 76 mm out. The axis
    // 262 mm from the scanner: its centre would fit, what reaches out does not.
    let mut pass = Pass::of(Box::new(|p| tube(p - Vec3::new(45.0, 10.0, 0.0), 30.0, 0.0, 80.0)));
    pass.distance_mm = 275.0;
    let (all, _) = window_of(&pass, 200.0, 600.0);
    let w = all.last().expect("the pass says something about the window");
    println!("off the axis: {w:?} -> {:?}", w.verdict(200.0, 600.0));
    match w.verdict(200.0, 600.0) {
        crate::WindowVerdict::MoveBack { cm } => assert!((1..=4).contains(&cm), "move {cm} cm back"),
        v => panic!("{v:?}"),
    }
}

#[test]
fn a_part_too_large_for_the_window_says_that_instead_of_a_move() {
    // A square box, half 210 mm to a side, reaching 297 mm out: no place of a 200-600 mm window
    // shows it whole, so moving the scanner would only trade the near side for the far one. (It
    // has to be seen from far enough for its sides to be in view at all; from 330 mm only its
    // top would be, which looks the same however it turns.)
    let mut pass = Pass::of(slab_shape(210.0));
    pass.still = room(360.0);
    pass.distance_mm = 500.0;
    let (all, _) = window_of(&pass, 200.0, 600.0);
    let w = all.last().expect("the pass says something about the window");
    println!("too large: {w:?} -> {:?}", w.verdict(200.0, 600.0));
    assert_eq!(w.verdict(200.0, 600.0), crate::WindowVerdict::TooLarge);
}

#[test]
fn the_word_about_the_distance_comes_early_and_goes_when_the_scanner_has_moved() {
    let mut pass = Pass::of(slab_shape(60.0));
    pass.distance_mm = 260.0;
    pass.turn = turning(240, 2.0);
    pass.scanner = Box::new(|i| (Vec3::new(0.0, -8.0 * i.saturating_sub(80).min(10) as f32, 0.0), 0.0));
    let mut t = Tracker::with_config(config());
    t.set_leave_out_still(true);
    let mut said = Vec::new();
    for i in 0..pass.turn.len() {
        let Some((k, depth)) = pass.frame(i) else { continue };
        t.current_pose = k.pose;
        let points: Vec<_> = k.points.iter().map(PackedPoint::unpack).collect();
        t.store_frame(&points, &points[..1], 0.1, 0.0, Some(&depth), true);
        t.flush();
        let v = t.part_window().map(|w| w.verdict(200.0, 600.0));
        if said.last().map(|s: &(usize, _)| s.1) != Some(v) {
            said.push((i, v));
        }
    }
    println!("said {said:?}");
    let first = said.iter().find(|(_, v)| matches!(v, Some(crate::WindowVerdict::MoveBack { .. }))).expect("it is said").0;
    assert!(first <= 75, "said after {} degrees", 2 * first);
    assert!(matches!(said.last().unwrap().1, None | Some(crate::WindowVerdict::Fits)), "it still says so after the move");
}

#[test]
fn the_advised_move_brings_the_part_into_the_window() {
    use crate::{PartWindow, WindowVerdict};
    let (near, far) = (250.0f32, 500.0f32);
    for size in 20..320 {
        for start in 100..700 {
            let part = |by: f32| PartWindow { near_mm: start as f32 + by, far_mm: (start + size) as f32 + by, doubt_mm: 1.3 };
            let after = |by: f32| part(by).verdict(near, far);
            match after(0.0) {
                WindowVerdict::Fits => {}
                WindowVerdict::MoveBack { cm } => assert_eq!(after(10.0 * cm as f32), WindowVerdict::Fits, "{size} mm from {start} mm, {cm} cm back"),
                WindowVerdict::MoveNearer { cm } => assert_eq!(after(-10.0 * cm as f32), WindowVerdict::Fits, "{size} mm from {start} mm, {cm} cm nearer"),
                WindowVerdict::TooLarge => assert!(size as f32 > far - near, "{size} mm from {start} mm would fit"),
            }
        }
    }
    // Between the window's two limits a small part still gets the least move.
    let small = PartWindow { near_mm: 220.0, far_mm: 320.0, doubt_mm: 1.3 };
    assert_eq!(small.verdict(near, far), WindowVerdict::MoveBack { cm: 4 });
}

#[test]
fn what_stands_still_is_said_for_the_place_the_scanner_is_at() {
    use crate::StillOut;
    // The scanner goes 30 mm back after 290 degrees.
    let mut pass = Pass::of(cylinder(45.0, 90.0));
    pass.turn = turning(290, 2.0);
    pass.scanner = Box::new(|i| (Vec3::new(0.0, if i < 145 { 0.0 } else { -30.0 }, 0.0), 0.0));
    let frames: Vec<_> = (0..pass.turn.len()).into_par_iter().filter_map(|i| Some((i, pass.frame(i)?))).collect();
    let mut t = Tracker::with_config(config());
    t.set_leave_out_still(true);
    let mut said = vec![(0, StillOut::Stays)];
    for (i, (k, depth)) in &frames {
        t.current_pose = k.pose;
        let points: Vec<_> = k.points.iter().map(PackedPoint::unpack).collect();
        t.store_frame(&points, &points[..1], 0.1, 0.0, Some(depth), true);
        t.flush();
        if said.last().unwrap().1 != t.still_out() {
            said.push((*i, t.still_out()));
        }
    }
    println!("said {said:?}");
    assert_eq!(said.iter().map(|s| s.1).collect::<Vec<_>>(), [StillOut::Stays, StillOut::LeftOut, StillOut::Stays, StillOut::LeftOutAtTheEnd]);
    assert_eq!(said[2].0, 145);
    // The next session: nothing about the distance before one of its own frames is merged.
    assert!(t.part_window().is_some());
    assert!(t.begin_locating());
    assert_eq!((t.part_window(), t.still_out()), (None, StillOut::LeftOutAtTheEnd));
    // A frame discarded before the pass goes on rebuilds it: nothing is said about the distance from
    // where the scanner stood in the earlier session.
    let id = t.keyframes().last().unwrap().id;
    assert!(t.set_discarded(id, true));
    assert_eq!(t.part_window(), None);
}

/// The least depth of a round part `r` out and `height` high about the axis.
fn nearest_depth(pass: &Pass, r: f32, height: f32) -> f32 {
    let (sin, cos) = pass.elevation_deg.to_radians().sin_cos();
    (0..=20).map(|k| pass.distance_mm - r * cos - (height * k as f32 / 20.0 - 40.0) * sin).fold(f32::INFINITY, f32::min)
}

/// A square box, half `half` mm to a side, 80 mm high.
fn slab_shape(half: f32) -> Shape {
    Box::new(move |p| slab(p, [0.0, 0.0, 40.0], [half, half, 40.0], 0.0))
}
