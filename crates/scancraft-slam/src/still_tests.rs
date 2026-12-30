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
        let seen = Seen { part: part.len(), part_lost: gone(&part), room: room.len(), room_gone: gone(&room) as f32 / room.len().max(1) as f32 };
        println!("{name}: part {} points, {} lost; around it {}, {:.1} % gone", seen.part, seen.part_lost, seen.room, 100.0 * seen.room_gone);
        seen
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

/// Every part of [`parts`] in a pass changed by `change` (which gets the part's reach too): whole, and
/// `share` of what is around it gone.
fn all_parts(what: &str, share: f32, change: impl Fn(&mut Pass, f32) + Sync) {
    let only = std::env::var("STILL_PART").unwrap_or_default();
    let seen: Vec<_> = parts().into_par_iter().filter(|(name, ..)| name.contains(&only)).map(|(name, reach, part)| {
        let mut pass = Pass::of(part);
        if name.starts_with("black") {
            // White is only what faces the axis, and the knob.
            pass.black = Box::new(|p, n| p.truncate().dot(n.truncate()) > -0.5 * p.truncate().length() && p.truncate().length() > 50.0);
        }
        change(&mut pass, reach);
        let name = format!("{what}, {name}");
        let seen = pass.check(&name);
        (name, seen)
    }).collect();
    seen.iter().for_each(|(name, seen)| seen.whole(name, share));
}

#[test]
fn no_part_loses_a_point_and_what_stands_around_it_goes() {
    all_parts("even", 0.8, |_, _| ());
}

#[test]
fn poses_that_drift() {
    // 2 degrees and 5 mm over the turn, and a little from frame to frame.
    all_parts("drift", 0.8, |pass, _| pass.wrong = Box::new(|i| {
        let (turn, shake) = (i as f32 / 180.0, |k: usize| ((i * k) % 17) as f32 / 8.0 - 1.0);
        (Vec3::new(4.0, -3.0, 0.0) * turn + 0.3 * Vec3::new(shake(5), shake(7), shake(11)), 2.0 * turn + 0.1 * shake(3))
    }));
}

#[test]
fn poses_that_are_wrong() {
    // More drift than a good pass has: it may leave more in, but takes nothing of the part.
    all_parts("strong drift", 0.0, |pass, _| pass.wrong = Box::new(|i| (Vec3::new(10.0, -8.0, 0.0) * (i as f32 / 180.0), 5.0 * i as f32 / 180.0)));
    // Two frames far off.
    all_parts("two frames off", 0.6, |pass, _| pass.wrong = Box::new(|i| if i == 50 || i == 110 { (Vec3::new(25.0, 10.0, 0.0), 12.0) } else { (Vec3::ZERO, 0.0) }));
}

#[test]
fn uneven_speed_and_stops() {
    all_parts("stop and go", 0.8, |pass, _| {
        let mut at = 0.0;
        pass.turn = (0..220).map(|i| {
            at += match i % 40 { 0..15 => 0.0, 15..30 => 1.5, _ => 6.0 };
            Some(at)
        }).collect();
    });
}

#[test]
fn turning_back() {
    all_parts("turning back", 0.8, |pass, _| pass.turn = (0..180).map(|i| Some(100.0 * (i as f32 * 0.03).sin())).collect());
}

#[test]
fn a_turntable_that_stands_at_first_and_frames_lost() {
    all_parts("late start, frames lost", 0.8, |pass, _| {
        pass.turn = (0..200).map(|i| (!(60..75).contains(&i) && i % 7 != 0).then_some((i as f32 - 30.0).max(0.0) * 2.2)).collect();
    });
}

#[test]
fn a_scanner_moved_by_hand() {
    all_parts("moved scanner", 0.6, |pass, _| {
        // It stands, is moved to another place while the platter turns, stands again, and is held in the hand.
        pass.scanner = Box::new(|i| {
            let moved = (i.saturating_sub(60)).min(20) as f32;
            let hand = i.saturating_sub(130) as f32;
            (Vec3::new(2.0 * moved + 1.5 * hand, 1.0 * moved, 1.5 * moved + 10.0 * (hand * 0.2).sin()), 0.7 * moved - 0.5 * hand)
        });
    });
}

#[test]
fn round_parts_seen_unevenly() {
    // The projector beside the camera sees other parts of a round inside than the camera does.
    all_parts("projector beside", 0.8, |pass, _| pass.projector_mm = 120.0);
    // The scanner looks past the axis: the picture ends 70 mm beside it.
    all_parts("cut at one side", 0.5, |pass, _| pass.scanner = Box::new(|_| (Vec3::new(-90.0, 0.0, 0.0), 0.0)));
}

#[test]
fn still_things_right_beside_the_part() {
    all_parts("8 mm beside", 0.6, |pass, reach| pass.still = room(reach + 8.0));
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
    pass.turn = turning(100, 2.0);
    let mut live = captured(&pass, |_| true);
    assert!(live.still_points_left_out() > 1000, "{}", live.still_points_left_out());
    let stored = |t: &Tracker| t.keyframes().iter().map(|k| Keyframe::from_data(k.to_data())).collect::<Vec<_>>();
    assert!(live.keyframes().iter().all(|k| k.leaves_out_still() && k.point_count() > 1000), "the frames keep all their points");
    let saved = Tracker::from_keyframes(config(), stored(&live));
    let all = shown(&live);
    assert_eq!(shown(&saved), all);
    // Without the second half, and with it again.
    let from = live.keyframes()[50].id;
    let ids: Vec<u64> = live.keyframes()[50..].iter().map(|k| k.id).collect();
    let half = Tracker::from_keyframes(config(), stored(&live).into_iter().take(50).collect());
    live.set_discarded_many(&ids.iter().map(|&id| (id, true)).collect::<Vec<_>>());
    assert_eq!(shown(&live), shown(&half));
    live.set_discarded_many(&ids.iter().map(|&id| (id, false)).collect::<Vec<_>>());
    assert_eq!(shown(&live), all);
    live.discard_from(from);
    assert_eq!(shown(&live), shown(&half));
}

#[test]
fn a_frame_without_the_rule_keeps_what_it_sees() {
    // The pass goes on with the rule switched off: what those frames show stays, the rest stays out.
    let mut pass = Pass::of(cylinder(45.0, 90.0));
    pass.turn = turning(110, 2.0);
    let off = captured(&pass, |_| false);
    assert_eq!(off.still_points_left_out(), 0);
    let mixed = captured(&pass, |i| i < 90);
    let on = captured(&pass, |_| true);
    let counts = [on.still_points_left_out(), mixed.still_points_left_out(), 0];
    assert!(counts[0] > counts[1] && counts[1] > 1000, "{counts:?}");
    assert_eq!(off.fused_points().len(), mixed.fused_points().len() + counts[1]);
}
