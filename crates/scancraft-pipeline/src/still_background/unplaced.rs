//! A last check for a stationary pose without a platter or colour support.
//! Texture need not give a single 3D correspondence to contradict "stationary".
//! These shifts can veto a pose, never supply one.

use glam::{Vec2, Vec3};
use scancraft_color::image_ops::{downsample2, to_gray, Gray};
use scancraft_core::{RgbImage, Transform};

pub(super) struct Unplaced {
    reference: Option<Gray>,
    at: u64,
    pose: Transform,
    direction: Vec2,
    intervals: u8,
    moved: bool,
    initial: glam::Quat,
    turned: bool,
    keys: Vec<(u64, u64)>,
}

fn picture(image: &RgbImage) -> Gray {
    downsample2(&downsample2(&to_gray(image)))
}

impl Unplaced {
    /// At most one comparison a second. Reset on a clock break, a moving
    /// pose or a missing vote. A single moving edge is insufficient.
    pub(super) fn check(
        run: &mut Option<Self>,
        at: u64,
        image: Option<&RgbImage>,
        pose: Transform,
        key: Option<(u64, u64)>,
    ) -> Option<Vec<(u64, u64)>> {
        let centre = Vec3::Y * 300.;
        if run
            .as_ref()
            .is_some_and(|r| !(r.at..=r.at.saturating_add(1600)).contains(&at))
        {
            *run = None;
        }
        let r = run.get_or_insert_with(|| Self {
            reference: None,
            at,
            pose,
            direction: Vec2::ZERO,
            intervals: 0,
            moved: false,
            initial: pose.rotation,
            turned: false,
            keys: Vec::new(),
        });
        // The alarm needs consecutive motion votes, but a missed vote
        // does not prove a keyframe. Preserve an earlier turn just as
        // the ordinary stationary-background notice does.
        r.turned |= pose.rotation.angle_between(r.initial).to_degrees() >= super::HYBRID_TURNS_DEG;
        r.moved |= pose.rotation.angle_between(r.pose.rotation).to_degrees() > 1.25
            || pose
                .transform_point3(centre)
                .distance(r.pose.transform_point3(centre))
                > 3.;
        // The depth stream can lead the first picture. Include those keys
        // only over a short gap without a demonstrated turn. Once a picture
        // was seen, losing the stream breaks the chain of evidence.
        let Some(image) = image else {
            if r.reference.is_some() {
                *run = None;
            } else {
                r.keys.extend(key);
            }
            return None;
        };
        let Some(reference) = r.reference.as_ref() else {
            if r.moved {
                if r.turned {
                    r.keys.clear();
                }
                r.pose = pose;
                r.moved = false;
            }
            r.at = at;
            r.reference = Some(picture(image));
            r.keys.extend(key);
            return None;
        };
        if at - r.at >= 1000 {
            let next = picture(image);
            let dir = if r.moved {
                Vec2::ZERO
            } else {
                shift(reference, &next)
            };
            r.moved = false;
            if dir == Vec2::ZERO || r.direction.dot(dir) < 0. {
                r.intervals = 0;
                if r.turned {
                    r.keys.clear();
                }
                r.pose = pose;
            } else {
                r.intervals += 1;
            }
            r.reference = Some(next);
            r.direction = dir;
            r.at = at;
        }
        r.keys.extend(key);
        (r.intervals >= 3).then(|| std::mem::take(&mut r.keys))
    }
}

/// Compare sparse 11×11 patches in the central half of the quarter-size
/// image. A vote needs texture and a much closer fit than zero displacement.
fn shift(a: &Gray, b: &Gray) -> Vec2 {
    let (w, h) = (a.width, a.height);
    if (w, h) != (b.width, b.height) || w < 64 || h < 64 {
        return Vec2::ZERO;
    }
    let mut textured = 0;
    let mut votes = Vec::new();
    for y in (h / 4..3 * h / 4).step_by(12) {
        for x in (w / 4..3 * w / 4).step_by(12) {
            let rows = |x: usize, y: usize| (0..11).map(move |i| (y + i - 5) * w + x - 5);
            let (mut sum, mut sq) = (0u32, 0u32);
            for i in rows(x, y) {
                for &v in &a.data[i..i + 11] {
                    sum += v as u32;
                    sq += (v as u32).pow(2);
                }
            }
            let spread = sq - sum * sum / 121;
            if spread < 9 * 121 {
                continue;
            }
            textured += 1;
            let error = |u, v| {
                let mut s = 0u32;
                for (i, j) in rows(x, y).zip(rows(u, v)) {
                    for k in 0..11 {
                        s += (a.data[i + k].abs_diff(b.data[j + k]) as u32).pow(2);
                    }
                }
                s
            };
            let still = error(x, y);
            let mut best = still;
            let mut delta = Vec2::ZERO;
            for v in y - 5..=y + 5 {
                for u in x - 8..=x + 8 {
                    let score = error(u, v);
                    if score < best {
                        best = score;
                        delta = Vec2::new(u as f32 - x as f32, v as f32 - y as f32);
                    }
                }
            }
            if best * 100 < still * 55 && best * 5 < spread * 4 && delta.length_squared() >= 4. {
                votes.push((x, y, delta));
            }
        }
    }
    if votes.len() < 12 {
        return Vec2::ZERO;
    }
    let median = |component: usize| {
        let mut values: Vec<_> = votes.iter().map(|(_, _, d)| d[component]).collect();
        *values
            .select_nth_unstable_by(votes.len() / 2, f32::total_cmp)
            .1
    };
    let mid = Vec2::new(median(0), median(1));
    let mut count = 0;
    let (mut left, mut right, mut top, mut bottom) = (w, 0, h, 0);
    for &(x, y, d) in &votes {
        if mid.distance(d) <= 2.5 && mid.dot(d) > 0. {
            count += 1;
            left = left.min(x);
            right = right.max(x);
            top = top.min(y);
            bottom = bottom.max(y);
        }
    }
    // The part must cover a share of the textured field too. The minimum
    // span on each axis alone can be met by scattered moving patches.
    if count >= 12 && count * 6 >= textured && count * 2 >= votes.len() && right - left >= w / 6 && bottom - top >= h / 6 {
        mid.normalize_or_zero()
    } else {
        Vec2::ZERO
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Quat;

    fn print(offset: usize) -> RgbImage {
        let data = (0..640 * 512)
            .map(|p| {
                let at = (p % 640) / 4 + 160 - offset + p / 640 / 4 * 160;
                ((at as u32).wrapping_mul(2654435761).rotate_left(11) % 32) as u8
            })
            .collect();
        RgbImage {
            width: 640,
            height: 512,
            channels: 1,
            data,
        }
    }

    #[test]
    fn small_moving_patches_among_still_texture_cannot_hold_a_pass() {
        let a = Gray { width: 640, height: 512, data: print(0).data };
        let mut b = a.clone();
        for y in (128..384).step_by(60) {
            for x in (160..480).step_by(60) {
                for j in y-5..=y+5 {
                    let i = j*640+x;
                    b.data[i-1..i+10].copy_from_slice(&a.data[i-5..i+6]);
                }
            }
        }
        assert_eq!(shift(&a, &b), Vec2::ZERO);
    }

    #[test]
    fn only_a_sustained_contradiction_takes_back_the_interval() {
        let mut run = None;
        assert!(Unplaced::check(&mut run, 0, None, Transform::default(), Some((0, 9))).is_none());
        for i in 0..4 {
            let keys = Unplaced::check(
                &mut run,
                i * 1000 + 1300,
                Some(&print(i as usize * 3)),
                Transform::default(),
                Some((i + 1, 10 + i)),
            );
            if i < 3 {
                assert!(keys.is_none());
            } else {
                assert_eq!(keys.unwrap(), [(0, 9), (1, 10), (2, 11), (3, 12), (4, 13)]);
            }
        }
    }

    #[test]
    fn jitter_breaks_the_vote_but_only_a_turn_protects_the_prefix() {
        for (angle, keep) in [(0.04, false), (0.5, true)] {
            let mut run = None;
            let initial =
                Transform::from_rotation_translation(Quat::from_rotation_z(angle), Vec3::ZERO);
            Unplaced::check(&mut run, 0, Some(&print(0)), initial, Some((0, 0)));
            for i in 1..=4 {
                let keys = Unplaced::check(
                    &mut run,
                    1000 * i,
                    Some(&print(i as usize * 3)),
                    Transform::default(),
                    Some((i, i)),
                );
                if i < 4 {
                    assert!(keys.is_none());
                } else {
                    assert_eq!(keys.unwrap().contains(&(0, 0)), !keep);
                }
            }
        }
    }

    #[test]
    fn still_reversing_interrupted_and_turning_sequences_do_not_alarm() {
        for case in 0..4 {
            let mut run = None;
            for i in 0..8 {
                let offset = match case {
                    0 => 0,
                    1 => i % 2,
                    _ => i,
                };
                let at = if case == 2 { i * 2000 } else { i * 1000 };
                let angle = if case == 3 { 0.05 * i as f32 } else { 0. };
                let pose =
                    Transform::from_rotation_translation(Quat::from_rotation_z(angle), Vec3::ZERO);
                assert!(Unplaced::check(
                    &mut run,
                    at,
                    Some(&print(offset as usize * 3)),
                    pose,
                    None
                )
                .is_none());
            }
        }
    }
}
