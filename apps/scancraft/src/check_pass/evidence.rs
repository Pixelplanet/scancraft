//! Decide what the shape check may pass on to the colour check.
use scancraft_core::Transform;
use scancraft_refine::closure::{
    judge::{compare_shape, Comparison},
    Picture,
};
use std::sync::atomic::AtomicBool;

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
                decline(report, frames);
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

fn decline(report: &mut Report, frames: &[StoredFrame]) {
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
/// True when independent evidence has selected the final placements. In
/// that case running another fit on those poses could move a rejected group.
pub(super) fn choose(
    report: &mut Report,
    frames: &[StoredFrame],
    motion: Option<TurntableMode>,
    pictures: &[Picture],
    cancel: &AtomicBool,
) -> Result<bool, scancraft_refine::Cancelled> {
    if !report.moved || report.decision != Decision::Changed {
        return Ok(false);
    }
    let fixed = match motion {
        Some(TurntableMode::TurntableContinuous | TurntableMode::TurntableStep) => true,
        Some(TurntableMode::HandheldFreeform) => false,
        _ => return Ok(false),
    };
    if !fixed {
        drop_spikes(report, frames);
    }
    let kept = |i: usize| !frames[i].data.discarded && !report.set_aside[i];
    let mut large = vec![false; frames.len()];
    if !fixed {
        for (i, f) in frames.iter().enumerate() {
            large[i] = kept(i)
                && super::surface_move_mm(
                    &f.data.points,
                    f.data.centroid,
                    &f.data.pose,
                    &report.poses[i],
                ) > 3.;
        }
        if !large.contains(&true) {
            return Ok(false);
        }
    }
    let mut pairs = compare_shape(frames, pictures, &report.poses, cancel)?;
    pairs.retain(|p| kept(p.a) && kept(p.b));
    Ok(decide(report, frames, motion, &pairs, &large))
}

/// What the held-out picture pairs (kept frames only) say about the shape proposal. True when
/// they selected the final placements.
fn decide(
    report: &mut Report,
    frames: &[StoredFrame],
    motion: Option<TurntableMode>,
    pairs: &[Comparison],
    large: &[bool],
) -> bool {
    let fixed = matches!(
        motion,
        Some(TurntableMode::TurntableContinuous | TurntableMode::TurntableStep)
    );
    if pairs.len() < 3 {
        if fixed {
            guard(report, frames, motion);
        }
        return false;
    }
    if !fixed && common_repair(frames, report, large) {
        let mut losses: Vec<_> = pairs
            .iter()
            .filter(|p| large[p.a] != large[p.b])
            .map(|p| p.after - p.before)
            .collect();
        if !supports(&mut losses) {
            return false;
        }
        // Keep the entire old trajectory rather than tear the repair apart.
        retain_supported(report, frames, &vec![false; frames.len()]);
        return true;
    }
    let take = if fixed {
        turntable(frames, report, pairs)
    } else {
        handheld(frames, report, pairs, large)
    };
    if fixed
        && (!take.contains(&true) || (take.contains(&false) && report.set_aside.contains(&true)))
    {
        decline(report, frames);
        return false;
    }
    retain_supported(report, frames, &take);
    true
}

fn retain_supported(report: &mut Report, frames: &[StoredFrame], take: &[bool]) {
    let at = |i: usize| {
        let f = &frames[i];
        (f.session, f.number, f.time_ms)
    };
    let restore: Vec<_> = frames
        .iter()
        .enumerate()
        .map(|(i, f)| {
            !take[i] && !f.data.discarded && !report.set_aside[i] && report.poses[i] != f.data.pose
        })
        .collect();
    if !restore.contains(&true) {
        return;
    }
    let mut groups = Vec::new();
    for g in report.groups.drain(..) {
        for run in g.frames.chunk_by(|&i, &j| restore[i] == restore[j]) {
            let first = run[0];
            let verdict = if restore[first] {
                if g.verdict == Verdict::Main {
                    report.moved_frames = report.moved_frames.saturating_sub(run.len());
                }
                Verdict::NotChecked("The pictures could not confirm this move.".into())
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
    for (i, &reset) in restore.iter().enumerate() {
        if reset {
            report.poses[i] = frames[i].data.pose;
        }
    }
    report.groups = groups;
    report.holdout = None;
    report.moved = frames
        .iter()
        .zip(&report.poses)
        .any(|(f, p)| f.data.pose != *p);
    if !report.moved {
        report.left_why = "The pictures could not confirm the moves.".into();
        if !report.set_aside.contains(&true) {
            report.decision = Decision::Unchanged(report.left_why.clone());
        }
    }
}

#[derive(Default)]
struct Votes {
    total: usize,
    closer: usize,
}
impl Votes {
    fn add(&mut self, better: bool) {
        self.total += 1;
        self.closer += usize::from(better);
    }
    fn supports(&self) -> bool {
        self.total >= 3 && self.closer * 5 > self.total * 3
    }
}

fn turntable(frames: &[StoredFrame], report: &Report, pairs: &[Comparison]) -> Vec<bool> {
    // A repeated but distorted shape can close beautifully. Check short
    // baselines for new distortion as well as returns for improvement.
    let n = frames.len();
    let bin = |i: usize| i * 8 / n;
    let mut take = [true; 8];
    let mut joined = [false; 8];
    let mut prev = None;
    for i in 0..n {
        if frames[i].data.discarded || report.set_aside[i] {
            continue;
        }
        if let Some(j) = prev {
            if bin(i) != bin(j) && !can_split(frames, &report.poses, j, i) {
                joined[bin(j)..bin(i)].fill(true);
            }
        }
        prev = Some(i);
    }
    loop {
        let mut next = take;
        for (k, ok) in next.iter_mut().enumerate() {
            if !*ok {
                continue;
            }
            let mut near = Vec::new();
            let mut far = Votes::default();
            let mut span = Votes::default();
            let mut seam = Votes::default();
            for p in pairs {
                let (a, b) = (bin(p.a), bin(p.b));
                if p.distant && a < k && k < b && take[a] && take[b] {
                    span.add(p.after < p.before);
                }
                if a != k && b != k {
                    continue;
                }
                let gap = match (take[a], take[b]) {
                    (true, true) => p.after,
                    (true, false) => p.move_a,
                    (false, true) => p.move_b,
                    (false, false) => continue,
                };
                if p.distant {
                    far.add(gap < p.before);
                } else {
                    if a != b && take[a] && take[b] {
                        let restored = if a == k { p.move_b } else { p.move_a };
                        seam.add(gap < restored);
                    }
                    near.push(gap / p.before.max(1e-6));
                }
            }
            near.sort_by(f64::total_cmp);
            // In a single revolution only the ends revisit one another.
            // A return spanning this stretch is insufficient on its own:
            // local pairs must also prefer moving this stretch to restoring it.
            *ok = (far.supports() || (far.total < 3 && span.supports() && seam.supports()))
                && near.len() >= 3
                && (near[(near.len() - 1) / 2] + near[near.len() / 2]) * 0.5 <= 1.2;
        }
        for k in 0..7 {
            if joined[k] {
                next[k + 1] &= next[k];
            }
        }
        for k in (0..7).rev() {
            if joined[k] {
                next[k] &= next[k + 1];
            }
        }
        if next == take {
            break;
        }
        take = next;
    }
    (0..n).map(|i| take[bin(i)]).collect()
}

// Split only where keeping either side changes the tracker's relative step
// by at most 1 degree and 1 mm at both observed surface centres.
fn can_split(frames: &[StoredFrame], proposed: &[Transform], i: usize, j: usize) -> bool {
    if frames[i].session != frames[j].session {
        return true;
    }
    [i, j].iter().all(|&k| {
        let old = &frames[k].data.pose;
        let diff = super::frame_delta(old, &proposed[k]);
        scancraft_align::rotation_angle(old.rotation, proposed[k].rotation).to_degrees() < 1.
            && [i, j].iter().all(|&m| {
                let f = frames[m].data;
                let c = f.pose.transform_point3(f.centroid);
                diff.transform_point3(c).distance(c) < 1.
            })
    })
}

fn supports(gains: &mut [f64]) -> bool {
    if gains.len() < 3 || gains.iter().filter(|&&g| g > 0.).count() * 5 <= gains.len() * 3 {
        return false;
    }
    gains.sort_by(f64::total_cmp);
    (gains[(gains.len() - 1) / 2] + gains[gains.len() / 2]) * 0.5 > 0.1
}

// A block that slipped as a rigid unit can be corrected by one transform.
// Its internal picture distances are invariant. Only pairs across the slip
// can contradict the repair. With no such evidence keep the existing shape
// proof and ordinary drift check. Never do this for a varying correction.
fn common_repair(frames: &[StoredFrame], report: &Report, large: &[bool]) -> bool {
    let mut moved = large
        .iter()
        .enumerate()
        .filter_map(|(i, &yes)| yes.then_some(i));
    let Some(i) = moved.next() else {
        return false;
    };
    if moved.clone().count() < 2 {
        return false;
    }
    let delta = |k: usize| super::frame_delta(&frames[k].data.pose, &report.poses[k]);
    let first = delta(i);
    moved.all(|j| {
        let other = delta(j);
        scancraft_align::rotation_angle(first.rotation, other.rotation).to_degrees() < 1.
            && [i, j].iter().all(|&k| {
                let f = frames[k].data;
                let c = f.pose.transform_point3(f.centroid);
                first
                    .transform_point3(c)
                    .distance(other.transform_point3(c))
                    < 1.
            })
    })
}

fn handheld(
    frames: &[StoredFrame],
    report: &Report,
    pairs: &[Comparison],
    large: &[bool],
) -> Vec<bool> {
    let kept: Vec<_> = (0..frames.len())
        .filter(|&i| !frames[i].data.discarded && !report.set_aside[i])
        .collect();
    let mut take = vec![true; frames.len()];
    let mut groups = Vec::new();
    for run in kept.chunk_by(|&i, &j| !can_split(frames, &report.poses, i, j)) {
        let indices: Vec<_> = run.iter().copied().filter(|&i| large[i]).collect();
        if indices.is_empty() {
            continue;
        }
        let votes: Vec<_> = pairs
            .iter()
            .filter(|p| indices.binary_search(&p.a).is_ok() || indices.binary_search(&p.b).is_ok())
            .collect();
        // Picture evidence on one end must not bless a large, unobserved
        // motion at the other. No extrapolation across a tracking gap.
        let covered = indices.iter().all(|&i| {
            votes.iter().any(|p| {
                [p.a, p.b]
                    .iter()
                    .any(|&j| indices.binary_search(&j).is_ok() && i.abs_diff(j) <= 3)
            })
        });
        if !covered || !supports(&mut votes.iter().map(|p| p.before - p.after).collect::<Vec<_>>())
        {
            for &i in run {
                take[i] = false;
            }
        } else {
            groups.push((run, votes));
        }
    }
    // A supporting partner might have reverted. Check the actual combined
    // placement, withdrawing support monotonically until every group stands.
    loop {
        let mut changed = false;
        for (run, votes) in &groups {
            if !take[run[0]] {
                continue;
            }
            let mut gains: Vec<_> = votes
                .iter()
                .map(|p| {
                    p.before
                        - match (take[p.a], take[p.b]) {
                            (true, true) => p.after,
                            (true, false) => p.move_a,
                            (false, true) => p.move_b,
                            (false, false) => p.before,
                        }
                })
                .collect();
            if !supports(&mut gains) {
                for &i in *run {
                    take[i] = false;
                }
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
    take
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
    fn frame(id: u64) -> KeyframeData {
        KeyframeData {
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
        }
    }
    fn check(turns: [f32; 3], motion: TurntableMode, continued: bool) -> Report {
        let data = [0, 1, 2].map(frame);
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
    fn example(n: usize, test: impl FnOnce(&[StoredFrame], &mut Report)) {
        let data: Vec<_> = (0..n as u64).map(frame).collect();
        let frames: Vec<_> = data
            .iter()
            .map(|f| StoredFrame {
                data: f,
                session: 0,
                number: f.id,
                time_ms: 100 + 50 * f.id,
            })
            .collect();
        let mut r = check([1., 2., 3.], TurntableMode::HandheldFreeform, false);
        r.poses = (0..n).map(|i| pose(i as f32 + 3.)).collect();
        r.set_aside = vec![false; n];
        r.moved_frames = n;
        r.groups[0].frames = (0..n).collect();
        test(&frames, &mut r);
    }
    fn vote(a: usize, b: usize, distant: bool) -> Comparison {
        Comparison {
            a,
            b,
            distant,
            before: 2.,
            after: 1.,
            move_a: 3.,
            move_b: 3.,
        }
    }
    #[test]
    fn one_turn_needs_local_seam_evidence_and_no_distorted_stretch() {
        example(32, |frames, r| {
            let mut pairs: Vec<_> = (0..3).map(|i| vote(i, 28 + i, true)).collect();
            assert!(!turntable(frames, r, &pairs).contains(&true));
            for i in 0..7 {
                for j in 0..3 {
                    pairs.push(vote(i * 4 + j, i * 4 + j + 4, false));
                }
            }
            assert!(turntable(frames, r, &pairs).iter().all(|&x| x));
            for p in &mut pairs {
                if (12..16).contains(&p.a) || (12..16).contains(&p.b) {
                    p.after = 3.;
                }
            }
            // Even the supported ends must stay put if the seam would tear.
            assert!(!turntable(frames, r, &pairs).contains(&true));
            r.poses = frames.iter().map(|f| f.data.pose).collect();
            let take = turntable(frames, r, &pairs);
            assert!(take[0] && !take[12] && take[31]);
        });
    }
    /// 32 frames of a turntable pass with a full return: far pairs between the two ends, near
    /// pairs along the way, and every frame seen 300 mm in front of the scanner. `turns` is each
    /// frame's proposed correction in degrees. Every frame gets its own: one common rigid
    /// correction would leave all the picture distances as they are.
    fn full_return(
        turns: impl Fn(usize) -> f32,
        test: impl FnOnce(&[StoredFrame], &mut Report, Vec<Comparison>),
    ) {
        let data: Vec<_> = (0..32)
            .map(|id| KeyframeData {
                centroid: Vec3::new(0., 0., 300.),
                ..frame(id)
            })
            .collect();
        let frames: Vec<_> = data
            .iter()
            .map(|f| StoredFrame {
                data: f,
                session: 0,
                number: f.id,
                time_ms: 100 + 50 * f.id,
            })
            .collect();
        let mut r = check([1., 2., 3.], TurntableMode::HandheldFreeform, false);
        r.poses = (0..32).map(|i| pose(i as f32 + turns(i))).collect();
        r.set_aside = vec![false; 32];
        r.moved_frames = 32;
        r.sparse_views = false;
        r.groups[0].frames = (0..32).collect();
        let mut pairs: Vec<_> = (0..3).map(|i| vote(i, 28 + i, true)).collect();
        for i in 0..7 {
            for j in 0..3 {
                pairs.push(vote(i * 4 + j, i * 4 + j + 4, false));
            }
        }
        test(&frames, &mut r, pairs);
    }

    fn outcome(
        frames: &[StoredFrame],
        r: &mut Report,
        pairs: &[Comparison],
    ) -> (bool, Vec<Transform>, Vec<bool>) {
        let mode = Some(TurntableMode::TurntableContinuous);
        let selected = decide(r, frames, mode, pairs, &[false; 32]);
        (selected, r.poses.clone(), r.set_aside.clone())
    }

    fn worsen(pairs: &mut [Comparison], frames: std::ops::Range<usize>) {
        for p in pairs {
            if frames.contains(&p.a) || frames.contains(&p.b) {
                p.after = 3.;
            }
        }
    }

    /// The turntable outcomes of `decide` that no later change may move.
    #[test]
    fn turntable_decisions_with_a_full_return_stay_as_they_are() {
        let large = |i: usize| 3. + 0.5 * i as f32;
        // All stretches supported: the proposal is kept.
        full_return(large, |frames, r, pairs| {
            let proposed = r.poses.clone();
            assert_eq!(outcome(frames, r, &pairs), (true, proposed, vec![false; 32]));
        });
        // One stretch distorted, moves too large to split: everything is declined.
        full_return(large, |frames, r, mut pairs| {
            worsen(&mut pairs, 12..16);
            let stored: Vec<_> = frames.iter().map(|f| f.data.pose).collect();
            assert_eq!(outcome(frames, r, &pairs), (false, stored, vec![false; 32]));
        });
        // Moves of 0.6 mm split, so part is taken and part refused. With a frame set aside
        // by the shape, such a mix is declined.
        let small = |i: usize| if i < 16 { 0.115 } else { -0.115 };
        full_return(small, |frames, r, mut pairs| {
            worsen(&mut pairs, 12..16);
            let proposed = r.poses.clone();
            let (selected, poses, _) = outcome(frames, r, &pairs);
            assert!(selected);
            assert_eq!((poses[0], poses[31]), (proposed[0], proposed[31]));
            assert_eq!(poses[12], frames[12].data.pose);
        });
        full_return(small, |frames, r, mut pairs| {
            worsen(&mut pairs, 12..16);
            r.set_aside[5] = true;
            let stored: Vec<_> = frames.iter().map(|f| f.data.pose).collect();
            assert_eq!(outcome(frames, r, &pairs), (false, stored, vec![false; 32]));
        });
    }

    #[test]
    fn large_handheld_move_needs_coverage_even_with_good_pairs_at_one_end() {
        example(24, |frames, r| {
            for i in [12, 13] {
                r.poses[i] = frames[i].data.pose;
            }
            let mut pairs: Vec<_> = (0..3).map(|i| vote(i, i + 1, false)).collect();
            for i in 14..23 {
                pairs.push(vote(i, i + 1, false));
            }
            let take = handheld(frames, r, &pairs, &[true; 24]);
            assert!(!take[0] && !take[10] && take[23]);
            // Not `pose(26.)`: Linux may round a constant angle's sine differently.
            let proposed = r.poses[23];
            retain_supported(r, frames, &take);
            assert_eq!(r.poses[10], frames[10].data.pose);
            assert_eq!(r.poses[23], proposed);
            assert_ne!(proposed, frames[23].data.pose);
            assert!(!r.set_aside.contains(&true));
            assert!(r.groups[0].frames.contains(&10));
        });
    }

    #[test]
    fn internal_pairs_cannot_disprove_a_shared_rigid_repair() {
        example(12, |frames, r| {
            let large: Vec<_> = (0..12).map(|i| i >= 6).collect();
            for i in 0..6 {
                r.poses[i] = frames[i].data.pose;
            }
            assert!(common_repair(frames, r, &large));
            r.poses[9] = pose(20.);
            assert!(!common_repair(frames, r, &large));
        });
    }
}
