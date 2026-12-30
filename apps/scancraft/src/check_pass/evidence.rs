//! Decide what the shape check may pass on to the colour check.
use scancraft_driver::TurntableMode;
use scancraft_refine::{Decision, Group, Report, StoredFrame, Verdict};

pub(super) fn guard(report: &mut Report, frames: &[StoredFrame], motion: Option<TurntableMode>) {
    if report.decision != Decision::Changed || !report.moved {
        return;
    }
    match motion {
        Some(TurntableMode::TurntableContinuous | TurntableMode::TurntableStep) => {
            // A free six-axis fit can slide a whole side of a turning part. With no
            // reliable free-space or orientation check, compare pictures at the
            // stored places instead. The proposed discards depended on that fit too.
            if report.sparse_views || report.flat_symmetry_risk {
                report.decision = Decision::Unchanged(
                    "The shape could not confirm the turntable motion. Checking the pictures at their stored places.".into(),
                );
                report.moved = false;
                report.moved_frames = 0;
                report.poses = frames.iter().map(|f| f.data.pose).collect();
                report.set_aside.fill(false);
                report.groups.clear();
                report.holdout = None;
                report.left_why.clear();
                report.free.clear();
            }
        }
        Some(TurntableMode::HandheldFreeform) => drop_spikes(report, frames),
        _ => {}
    }
}

// A large correction can be a real rescue. Reject only a new, isolated turn
// out and straight back in a short continuous sequence. Never interpolate a
// replacement. Use the same input for every decision, including adjacent ones.
fn drop_spikes(report: &mut Report, frames: &[StoredFrame]) {
    let mut drop = vec![false; frames.len()];
    let angle = |a, b| scancraft_align::rotation_angle(a, b).to_degrees();
    for (i, triple) in frames.windows(3).enumerate() {
        let [a, b, c] = triple else { unreachable!() };
        if triple
            .iter()
            .any(|f| f.data.discarded || f.session != b.session)
            || report.set_aside[i..i + 3].contains(&true)
            || !(a.time_ms > 0 && a.time_ms < b.time_ms && b.time_ms < c.time_ms)
            || c.time_ms - a.time_ms > 200
            || b.data.pose == report.poses[i + 1]
        {
            continue;
        }
        let old = angle(a.data.pose.rotation, b.data.pose.rotation)
            .max(angle(b.data.pose.rotation, c.data.pose.rotation));
        let [x, y, z] = [i, i + 1, i + 2].map(|j| report.poses[j].rotation);
        let excursion = angle(x, y).min(angle(y, z));
        drop[i + 1] = excursion > 8. && excursion > 4. * old && excursion > 2. * angle(x, z);
    }
    if !drop.contains(&true) {
        return;
    }
    let at = |i: usize| {
        let f = &frames[i];
        (f.session, f.number, f.time_ms)
    };
    let mut groups = Vec::new();
    for g in report.groups.drain(..) {
        for run in g.frames.chunk_by(|&i, &j| drop[i] == drop[j]) {
            let first = run[0];
            let verdict = if drop[first] {
                for &i in run {
                    report.set_aside[i] = true;
                    report.poses[i] = frames[i].data.pose;
                }
                if g.verdict == Verdict::Main {
                    report.moved_frames -= run.len();
                }
                Verdict::SetAside(
                    "The proposed turn disagrees with both neighbouring frames.".into(),
                )
            } else {
                g.verdict.clone()
            };
            groups.push(Group {
                frames: run.to_vec(),
                first: at(first),
                last: at(*run.last().unwrap()),
                points: run.iter().map(|&i| frames[i].data.points.len()).sum(),
                verdict,
            });
        }
    }
    report.groups = groups;
    report.moved = frames
        .iter()
        .zip(&report.poses)
        .any(|(f, p)| f.data.pose != *p);
    if !report.moved {
        report.left_why = "The proposed turns disagreed with neighbouring frames.".into();
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Quat, Vec3};
    use scancraft_core::Transform;
    use scancraft_slam::KeyframeData;
    fn pose(deg: f32) -> Transform {
        Transform::from_rotation_translation(Quat::from_rotation_y(deg.to_radians()), Vec3::ZERO)
    }
    fn check(turns: [f32; 3], motion: TurntableMode, continued: bool) -> Report {
        let data = [0, 1, 2].map(|id| KeyframeData {
            id,
            pose: pose(id as f32),
            rmse_mm: 0.,
            visibility_conflict: 0.,
            new_points: 0,
            discarded: false,
            keyframe: true,
            imu: None,
            centroid: Vec3::ZERO,
            points: vec![],
            view: None,
            registration: vec![],
            coarse_voxels: None,
            leave_out_still: false,
        });
        let frames = data
            .iter()
            .map(|data| StoredFrame {
                data,
                session: u32::from(continued && data.id == 2),
                number: data.id,
                time_ms: 100 + 50 * data.id,
            })
            .collect::<Vec<_>>();
        let mut r = Report {
            decision: Decision::Changed,
            poses: turns.map(pose).to_vec(),
            set_aside: vec![false; 3],
            moved: true,
            moved_frames: 3,
            left_why: String::new(),
            groups: vec![Group {
                frames: vec![0, 1, 2],
                first: (0, 0, 100),
                last: (0, 2, 200),
                points: 0,
                verdict: Verdict::Main,
            }],
            holdout: None,
            links: Default::default(),
            free: vec![],
            sparse_views: true,
            flat_symmetry_risk: false,
        };
        guard(&mut r, &frames, Some(motion));
        r
    }
    #[test]
    fn sparse_turntable_fit_does_not_change_the_input_to_colour() {
        for mode in [
            TurntableMode::TurntableContinuous,
            TurntableMode::TurntableStep,
        ] {
            let r = check([1., 2., 3.], mode, false);
            assert!(!r.judged());
            assert_eq!(r.poses, [pose(0.), pose(1.), pose(2.)]);
            assert!(!r.moved && r.groups.is_empty());
        }
    }
    #[test]
    fn set_aside_only_the_isolated_new_turn_within_one_session() {
        let mode = TurntableMode::HandheldFreeform;
        let r = check([4., 17., 6.], mode, false);
        assert_eq!(r.set_aside, [false, true, false]);
        assert_eq!(r.poses, [pose(4.), pose(1.), pose(6.)]);
        assert_eq!(r.moved_frames, 2);
        assert!(matches!(r.groups[1].verdict, Verdict::SetAside(_)));
        assert_eq!(r.groups[2].first, (0, 2, 200));
        assert_eq!(check([4., 17., 6.], mode, true).set_aside, [false; 3]);
        assert_eq!(check([4., 17., 18.], mode, false).set_aside, [false; 3]);
    }
}
