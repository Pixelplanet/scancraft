//! Decide what the shape check may pass on to the colour check.
use glam::Vec3;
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
                decline(
                    report,
                    frames,
                    "The shape could not confirm the turntable motion, so its correction was not used.",
                );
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

/// Why a turntable proposal the pictures speak against was not used.
const PICTURES_REFUSED: &str =
    "The colour pictures did not confirm the correction the shape proposed, so it was not used.";

/// Said with a kept turntable correction that no picture pair could speak for or against.
const PICTURES_BLIND: &str =
    "The colour pictures could not check the whole correction. Compare New and Before before you use it.";

fn decline(report: &mut Report, frames: &[StoredFrame], why: &str) {
    report.decision = Decision::Unchanged(why.into());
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
    // A pass without a return cannot be judged by returns. The shape proof stands,
    // unless it warned itself or the near pictures that see a move get clearly worse.
    if fixed && pairs.iter().filter(|p| p.distant).count() < 3 {
        let (tells, moved) = sight(frames, report, pairs);
        let near: Vec<_> = (pairs.iter().zip(tells))
            .filter_map(|(p, t)| (t && !p.distant).then_some(p))
            .collect();
        if distorts_somewhere(frames, &near) {
            decline(report, frames, PICTURES_REFUSED);
        } else {
            guard(report, frames, motion);
            if report.decision == Decision::Changed && !saw_every_move(frames, report, &near, &moved)
            {
                report.free.push(PICTURES_BLIND.into());
            }
        }
        return false;
    }
    if pairs.len() < 3 {
        return false;
    }
    if !fixed && common_repair(frames, report, large) {
        let mut losses: Vec<_> = pairs
            .iter()
            .filter(|p| large[p.a] != large[p.b])
            .map(|p| p.after - p.before)
            .collect();
        if supports(&mut losses) {
            // Keep the entire old trajectory rather than tear the repair apart.
            retain_supported(report, frames, &vec![false; frames.len()]);
        }
        // Nothing was selected, so the drift check still runs.
        return false;
    }
    let take = if fixed {
        turntable(frames, report, pairs)
    } else {
        handheld(frames, report, pairs, large)
    };
    if fixed
        && (!take.contains(&true) || (take.contains(&false) && report.set_aside.contains(&true)))
    {
        decline(report, frames, PICTURES_REFUSED);
        return false;
    }
    retain_supported(report, frames, &take);
    // A handheld pass whose large moves were all refused has had nothing selected: it may
    // still have drifted, so the drift check follows. Small moves that stayed do not count.
    fixed || (0..frames.len()).any(|i| large[i] && report.poses[i] != frames[i].data.pose)
}

/// Whether every run of neighbouring eighths with a moved frame has three of these pairs.
fn saw_every_move(
    frames: &[StoredFrame],
    report: &Report,
    pairs: &[&Comparison],
    moved: &[bool],
) -> bool {
    let bin = |i: usize| i * 8 / frames.len();
    let mut touched = [false; 8];
    for (i, f) in frames.iter().enumerate() {
        touched[bin(i)] |= moved[i] && !f.data.discarded && !report.set_aside[i];
    }
    let eighths = [0, 1, 2, 3, 4, 5, 6, 7];
    eighths
        .chunk_by(|&a, &b| touched[a] == touched[b])
        .filter(|run| touched[run[0]])
        .all(|run| {
            let seeing = pairs
                .iter()
                .filter(|p| run.contains(&bin(p.a)) || run.contains(&bin(p.b)));
            seeing.count() >= 3
        })
}

/// Whether in some eighth of the pass the near pairs (three at least) are typically more than
/// 1.2 times as far apart with the proposal as without. Give it the pairs that tell something:
/// those inside a block that moved as one read the same and would outvote those across its seam.
fn distorts_somewhere(frames: &[StoredFrame], pairs: &[&Comparison]) -> bool {
    let bin = |i: usize| i * 8 / frames.len();
    (0..8).any(|k| {
        let mut ratios: Vec<_> = pairs
            .iter()
            .filter(|p| !p.distant && (bin(p.a) == k || bin(p.b) == k))
            .map(|p| p.after / p.before.max(1e-6))
            .collect();
        ratios.sort_by(f64::total_cmp);
        ratios.len() >= 3
            && (ratios[(ratios.len() - 1) / 2] + ratios[ratios.len() / 2]) * 0.5 > 1.2
    })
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
                // "where it was stored" is what counts them with the frames that stayed.
                Verdict::NotChecked(
                    "The pictures could not confirm this move, so it stays where it was stored."
                        .into(),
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

/// A pair tells nothing, and a turntable stretch is untouched, when the proposal changes no
/// distance by this much at the observed centres, mm: pictures cannot see so little.
const TELLS_MM: f32 = 0.3;

/// Where a frame's surface was seen, at its stored place: the observed centre first, then six
/// points one RMS radius of the frame's points away from it.
fn observed(frame: &StoredFrame) -> [Vec3; 7] {
    let f = frame.data;
    let spread: f32 = f
        .points
        .iter()
        .map(|(p, _)| Vec3::from_slice(p).distance_squared(f.centroid))
        .sum();
    let r = (spread / f.points.len().max(1) as f32).sqrt();
    [Vec3::ZERO, Vec3::X, Vec3::NEG_X, Vec3::Y, Vec3::NEG_Y, Vec3::Z, Vec3::NEG_Z]
        .map(|axis| f.pose.transform_point3(f.centroid + axis * r))
}

/// Whether two changes of place put these points apart. The centre decides at `TELLS_MM`. It
/// does not show a turn about an axis through it, so the points around it decide too, at twice
/// that: they also carry the small turns a shape fit scatters over frames it hardly moves.
fn differ(seen: &[Vec3; 7], x: &Transform, y: &Transform) -> bool {
    seen.iter().enumerate().any(|(k, &p)| {
        let limit = if k == 0 { TELLS_MM } else { 2. * TELLS_MM };
        x.transform_point3(p).distance(y.transform_point3(p)) >= limit
    })
}

/// Which pairs tell something about the proposal, and which frames it moves.
fn sight(frames: &[StoredFrame], report: &Report, pairs: &[Comparison]) -> (Vec<bool>, Vec<bool>) {
    let seen: Vec<_> = frames.iter().map(observed).collect();
    let delta: Vec<_> = frames
        .iter()
        .zip(&report.poses)
        .map(|(f, proposed)| super::frame_delta(&f.data.pose, proposed))
        .collect();
    let tells = pairs
        .iter()
        .map(|p| {
            [p.a, p.b]
                .iter()
                .any(|&i| differ(&seen[i], &delta[p.a], &delta[p.b]))
        })
        .collect();
    let moved = (0..frames.len())
        .map(|i| differ(&seen[i], &delta[i], &Transform::default()))
        .collect();
    (tells, moved)
}

fn turntable(frames: &[StoredFrame], report: &Report, pairs: &[Comparison]) -> Vec<bool> {
    // A repeated but distorted shape can close beautifully. Check short
    // baselines for new distortion as well as returns for improvement.
    let n = frames.len();
    let bin = |i: usize| i * 8 / n;
    let (tells, moved) = sight(frames, report, pairs);
    // A stretch the proposal leaves where it is cannot come closer and needs no evidence:
    // taking and restoring it are the same. It neither vetoes nor hands on a refusal.
    let (mut filled, mut touched) = ([false; 8], [false; 8]);
    let mut joins = Vec::new();
    let mut prev = None;
    for i in 0..n {
        if frames[i].data.discarded || report.set_aside[i] {
            continue;
        }
        filled[bin(i)] = true;
        touched[bin(i)] |= moved[i];
        if let Some(j) = prev {
            if bin(i) != bin(j) && !can_split(frames, &report.poses, j, i) {
                joins.push((bin(j), bin(i)));
            }
        }
        prev = Some(i);
    }
    joins.retain(|&(a, b)| touched[a] && touched[b]);
    let mut take = [true; 8];
    loop {
        let mut next = take;
        for (k, ok) in next.iter_mut().enumerate() {
            if !*ok || !touched[k] {
                continue;
            }
            let mut near = Vec::new();
            let mut far = Votes::default();
            let mut span = Votes::default();
            let mut seam = Votes::default();
            for (p, &tells) in pairs.iter().zip(&tells) {
                let (a, b) = (bin(p.a), bin(p.b));
                if tells && p.distant && a < k && k < b && take[a] && take[b] {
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
                    if tells {
                        far.add(gap < p.before);
                    }
                } else {
                    // This vote compares the proposal with restoring stretch k alone: a
                    // pair says nothing about that only when its end in k does not move.
                    let end = if a == k { p.a } else { p.b };
                    if moved[end] && a != b && take[a] && take[b] {
                        let restored = if a == k { p.move_b } else { p.move_a };
                        seam.add(gap < restored);
                    }
                    // Silent pairs count here: this looks for new distortion.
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
        for &(a, b) in &joins {
            next[b] &= next[a];
        }
        for &(a, b) in joins.iter().rev() {
            next[a] &= next[b];
        }
        if next == take {
            break;
        }
        take = next;
    }
    log::debug!(
        "Check Pass, turntable: {} stretches untouched, {} of {} distant pairs told nothing",
        (0..8).filter(|&k| filled[k] && !touched[k]).count(),
        pairs.iter().zip(&tells).filter(|(p, &t)| p.distant && !t).count(),
        pairs.iter().filter(|p| p.distant).count(),
    );
    // With every moved stretch refused there is nothing to select.
    if touched.contains(&true) && !(0..8).any(|k| touched[k] && take[k]) {
        take = [false; 8];
    }
    (0..n).map(|i| take[bin(i)]).collect()
}

// Split only where keeping either side changes the tracker's relative step
// by at most 1 degree and 1 mm at both observed surface centres.
fn can_split(frames: &[StoredFrame], proposed: &[Transform], i: usize, j: usize) -> bool {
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

/// Whether every pair, as (before, now), is clearly worse: more than 1.2 times as far apart,
/// and by more than the 0.1 mm that counts as a gain.
fn all_contradict(mut pairs: impl Iterator<Item = (f64, f64)>) -> bool {
    pairs.all(|(before, now)| now > 1.2 * before && now - before > 0.1)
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
    moved.all(|j| same_correction(frames, report, i, j))
}

// Whether the proposal corrects two frames by one transform, to 1 degree and
// 1 mm at both observed surface centres.
fn same_correction(frames: &[StoredFrame], report: &Report, i: usize, j: usize) -> bool {
    let delta = |k: usize| super::frame_delta(&frames[k].data.pose, &report.poses[k]);
    let (first, other) = (delta(i), delta(j));
    scancraft_align::rotation_angle(first.rotation, other.rotation).to_degrees() < 1.
        && [i, j].iter().all(|&k| {
            let f = frames[k].data;
            let c = f.pose.transform_point3(f.centroid);
            first
                .transform_point3(c)
                .distance(other.transform_point3(c))
                < 1.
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
    // Blocks: stretches of one session without a jump in the correction. A block
    // is rigid when all of it moves as one: its own picture distances cannot
    // change then. A slow drift has no jump but is not rigid.
    let mut block = vec![usize::MAX; frames.len()];
    let mut rigid = Vec::new();
    let mut large_in = Vec::new();
    let mut first = 0;
    for (n, &i) in kept.iter().enumerate() {
        if n == 0
            || frames[i].session != frames[kept[n - 1]].session
            || !same_correction(frames, report, kept[n - 1], i)
        {
            first = i;
            rigid.push(true);
            large_in.push(0);
        }
        block[i] = rigid.len() - 1;
        rigid[block[i]] &= same_correction(frames, report, first, i);
        large_in[block[i]] += usize::from(large[i]);
    }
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
        // A pair inside one rigid block reads the same before and after: it has no say.
        let told: Vec<_> = votes
            .iter()
            .copied()
            .filter(|p| block[p.a] != block[p.b] || !rigid[block[p.a]])
            .collect();
        // With next to nothing to say the pictures cannot confirm a move, so the shape proof
        // stands. One or two of them that all speak against it are not silence: see below.
        if told.len() < 3 {
            if !told.is_empty() {
                groups.push((run, told));
            }
            continue;
        }
        // Picture evidence on one end must not bless a large, unobserved
        // motion at the other. No extrapolation across a tracking gap. A rigid
        // block of some size is one motion, and a pair that tells covers it.
        let covered = indices.iter().all(|&i| {
            let b = block[i];
            votes.iter().any(|p| {
                [p.a, p.b]
                    .iter()
                    .any(|&j| indices.binary_search(&j).is_ok() && i.abs_diff(j) <= 3)
            }) || (rigid[b]
                && large_in[b] >= 3
                && told.iter().any(|p| block[p.a] == b || block[p.b] == b))
        });
        if !covered || !supports(&mut told.iter().map(|p| p.before - p.after).collect::<Vec<_>>())
        {
            for &i in run {
                take[i] = false;
            }
        } else {
            groups.push((run, told));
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
            let placed = votes.iter().map(|p| {
                let now = match (take[p.a], take[p.b]) {
                    (true, true) => p.after,
                    (true, false) => p.move_a,
                    (false, true) => p.move_b,
                    (false, false) => p.before,
                };
                (p.before, now)
            });
            let stands = if votes.len() < 3 {
                !all_contradict(placed)
            } else {
                supports(&mut placed.map(|(before, now)| before - now).collect::<Vec<_>>())
            };
            if !stands {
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
    use glam::Quat;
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
        // Seen 300 mm in front of the scanner and each frame corrected differently: with one
        // common rigid correction no picture distance could change.
        let data: Vec<_> = (0..32)
            .map(|id| KeyframeData {
                centroid: Vec3::new(0., 0., 300.),
                ..frame(id)
            })
            .collect();
        example(32, |frames, r| {
            let frames: Vec<_> = frames
                .iter()
                .map(|f| StoredFrame {
                    data: &data[f.number as usize],
                    ..*f
                })
                .collect();
            let frames = &frames[..];
            r.poses = (0..32).map(|i| pose(i as f32 * 1.5 + 3.)).collect();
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
            // With nothing moved there is nothing to refuse.
            r.poses = frames.iter().map(|f| f.data.pose).collect();
            assert!(turntable(frames, r, &pairs).iter().all(|&x| x));
            // Moves of 0.6 mm can be split at the seams: the distorted stretch alone stays.
            r.poses = (0..32)
                .map(|i| pose(i as f32 + if i < 16 { 0.115 } else { -0.115 }))
                .collect();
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

    /// Two turns of 400 frames each, every frame seen 300 mm in front of the scanner, with the
    /// frames in `slip` proposed 1.5 degrees (8 mm) from where they are stored. Distant pairs
    /// join the same side of the two turns, near pairs follow along. A pair that touches a
    /// slipped frame is 4 mm apart as stored and `after` mm as proposed; the others stay as
    /// close as they were.
    fn two_turns(
        slip: std::ops::Range<usize>,
        after: f64,
        test: impl FnOnce(&[StoredFrame], &Report, Vec<Comparison>),
    ) {
        let data: Vec<_> = (0..800)
            .map(|id| KeyframeData {
                pose: pose(id as f32 * 0.9),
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
        r.poses = (0..800)
            .map(|i| pose(i as f32 * 0.9 + if slip.contains(&i) { 1.5 } else { 0. }))
            .collect();
        r.set_aside = vec![false; 800];
        r.sparse_views = false;
        let pair = |a: usize, b: usize, distant: bool| {
            let (x, y) = (slip.contains(&a), slip.contains(&b));
            let (before, moved) = if x || y { (4., after) } else { (0.5, 0.5) };
            let one = |first: bool| match (x, y) {
                (true, false) if first => moved,
                (false, true) if !first => moved,
                _ => before,
            };
            Comparison {
                a,
                b,
                distant,
                before,
                after: moved,
                move_a: one(true),
                move_b: one(false),
            }
        };
        let mut pairs: Vec<_> = (0..400).step_by(5).map(|i| pair(i, i + 400, true)).collect();
        pairs.extend((0..795).step_by(5).map(|i| pair(i, i + 5, false)));
        test(&frames, &r, pairs);
    }

    const SLIPS: [std::ops::Range<usize>; 4] = [250..280, 250..350, 250..450, 500..800];

    #[test]
    fn a_slip_is_taken_though_the_rest_of_the_turntable_pass_cannot_come_closer() {
        for slip in SLIPS {
            two_turns(slip.clone(), 0.5, |frames, r, pairs| {
                let take = turntable(frames, r, &pairs);
                assert!(slip.clone().all(|i| take[i]), "{slip:?}");
                // Stretches the proposal does not touch are taken as well: it is the same.
                assert!(take[0] && take[799], "{slip:?}");
            });
        }
    }

    #[test]
    fn a_slip_the_pictures_contradict_is_refused() {
        for slip in SLIPS {
            // 1.1 times as far apart passes the near-pair limit; the far pairs must refuse.
            two_turns(slip.clone(), 4.4, |frames, r, pairs| {
                assert!(!turntable(frames, r, &pairs).contains(&true), "{slip:?}");
            });
        }
    }

    #[test]
    fn a_whole_second_turn_that_comes_closer_is_taken() {
        two_turns(400..800, 0.5, |frames, r, pairs| {
            assert!(turntable(frames, r, &pairs).iter().all(|&t| t));
        });
    }

    #[test]
    fn a_slip_with_fewer_than_three_pairs_is_refused() {
        two_turns(250..280, 0.5, |frames, r, mut pairs| {
            let mut left = 2;
            pairs.retain(|p| {
                if !(250..280).contains(&p.a) && !(250..280).contains(&p.b) {
                    return true;
                }
                let kept = p.distant && left > 0;
                left -= usize::from(kept);
                kept
            });
            assert!(!turntable(frames, r, &pairs).contains(&true));
        });
    }

    #[test]
    fn a_turn_about_an_axis_through_the_centre_is_still_seen() {
        let centre = Vec3::new(0., 0., 300.);
        let data = KeyframeData {
            pose: pose(0.),
            centroid: centre,
            points: [-50., 50.]
                .map(|x| ((centre + Vec3::X * x).to_array(), [0, 0, 127]))
                .to_vec(),
            ..frame(0)
        };
        let seen = observed(&StoredFrame {
            data: &data,
            session: 0,
            number: 0,
            time_ms: 0,
        });
        let about_centre = |deg: f32| {
            let r = Quat::from_rotation_y(deg.to_radians());
            Transform::from_rotation_translation(r, centre - r * centre)
        };
        // 50 mm around the centre: 1 degree is 0.9 mm there, 0.3 degrees is 0.26 mm.
        assert!(differ(&seen, &about_centre(1.), &Transform::default()));
        assert!(!differ(&seen, &about_centre(0.3), &Transform::default()));
    }

    /// `corrections` in degrees, one per frame; `sessions` likewise.
    fn handheld_case(
        corrections: &[f32],
        sessions: impl Fn(usize) -> u32,
        test: impl FnOnce(&[StoredFrame], &Report, &[bool]),
    ) {
        example(corrections.len(), |frames, r| {
            let frames: Vec<_> = frames
                .iter()
                .enumerate()
                .map(|(i, f)| StoredFrame {
                    session: sessions(i),
                    ..*f
                })
                .collect();
            r.poses = (corrections.iter().enumerate())
                .map(|(i, c)| pose(i as f32 + c))
                .collect();
            let large: Vec<_> = corrections.iter().map(|&c| c != 0.).collect();
            test(&frames, r, &large);
        });
    }

    fn scored(a: usize, b: usize, before: f64, after: f64) -> Comparison {
        Comparison {
            before,
            after,
            ..vote(a, b, false)
        }
    }

    #[test]
    fn a_short_slip_the_pictures_cannot_see_keeps_its_repair() {
        let mut turns = [0.; 24];
        turns[12] = 8.;
        handheld_case(&turns, |_| 0, |frames, r, large| {
            let pairs: Vec<_> = (0..5)
                .chain(17..22)
                .map(|i| scored(i, i + 1, 1., 1.))
                .collect();
            assert!(handheld(frames, r, &pairs, large)[12]);
        });
    }

    /// Unmoved, then 6 degrees, then 12: 20 pairs inside each block that no correction can
    /// change, and 6 across each seam. `seam` is what those are after the correction.
    fn three_blocks(seam: Option<f64>, sessions: bool, expected: bool) {
        let turns: Vec<f32> = (0..36).map(|i| (i / 12) as f32 * 6.).collect();
        let session = |i: usize| if sessions { (i / 12) as u32 } else { 0 };
        handheld_case(&turns, session, |frames, r, large| {
            let mut pairs = Vec::new();
            for block in [0, 12, 24] {
                for k in 0..20 {
                    let a = block + k % 11;
                    pairs.push(scored(a, a + 1, 1., 1.));
                }
            }
            if let Some(after) = seam {
                for start in [12, 24] {
                    for k in 1..=6 {
                        pairs.push(scored(start - k, start + k - 1, 3., after));
                    }
                }
            }
            let take = handheld(frames, r, &pairs, large);
            assert!((12..36).all(|i| take[i] == expected), "{take:?}");
        });
    }

    #[test]
    fn pairs_inside_a_rigid_block_do_not_outvote_the_pairs_across_its_seam() {
        three_blocks(Some(0.5), false, true);
        three_blocks(None, true, true);
        three_blocks(Some(5.), false, false);
    }

    #[test]
    fn a_large_move_far_from_every_picture_is_refused_outside_rigid_blocks() {
        // Every frame its own correction, so no block is rigid.
        let turns: Vec<f32> = (0..24).map(|i| if i % 2 == 0 { 5. } else { 8. }).collect();
        handheld_case(&turns, |_| 0, |frames, r, large| {
            let pairs: Vec<_> = (0..3)
                .chain(15..23)
                .map(|i| scored(i, i + 1, 2., 1.))
                .collect();
            assert!(!handheld(frames, r, &pairs, large).contains(&true));
        });
    }

    #[test]
    fn a_session_boundary_does_not_tear_one_correction_apart() {
        let turns: Vec<f32> = (0..24).map(|i| (i as f32 * 6. / 11.).min(6.)).collect();
        handheld_case(&turns, |i| u32::from(i >= 12), |frames, r, large| {
            let mut pairs: Vec<_> = (0..11).map(|i| scored(i, i + 1, 2., 1.)).collect();
            pairs.extend((12..23).map(|i| scored(i, i + 1, 1., 1.)));
            let take = handheld(frames, r, &pairs, large);
            assert_eq!(take[11], take[12]);
        });
    }

    #[test]
    fn a_session_boundary_does_not_split_a_turntable_correction() {
        let data: Vec<_> = (0..32)
            .map(|id| KeyframeData {
                centroid: Vec3::new(0., 0., 300.),
                ..frame(id)
            })
            .collect();
        example(32, |frames, r| {
            let frames: Vec<_> = frames
                .iter()
                .enumerate()
                .map(|(i, f)| StoredFrame {
                    data: &data[i],
                    session: u32::from(i >= 16),
                    ..*f
                })
                .collect();
            r.poses = (0..32).map(|i| pose(i as f32 * 1.5 + 3.)).collect();
            // Returns inside the first session only.
            let mut pairs: Vec<_> = (0..3).map(|i| vote(i, 12 + i, true)).collect();
            for i in 0..7 {
                for j in 0..3 {
                    pairs.push(vote(i * 4 + j, i * 4 + j + 4, false));
                }
            }
            assert!(!turntable(&frames, r, &pairs).contains(&true));
        });
    }

    /// `decide` on a handheld pass of 24 frames, all moved alike unless `turns` says otherwise.
    /// Every pair joins two frames that differ in correction, or two frames of a growing one.
    fn handheld_selected(turns: impl Fn(usize) -> f32, pairs: &[Comparison]) -> bool {
        let corrections: Vec<_> = (0..24).map(turns).collect();
        let mut selected = false;
        handheld_case(&corrections, |_| 0, |frames, r, large| {
            let mut r = r.clone();
            let mode = Some(TurntableMode::HandheldFreeform);
            selected = decide(&mut r, frames, mode, pairs, large);
        });
        selected
    }

    #[test]
    fn the_drift_check_follows_when_the_pictures_refuse_every_large_move() {
        let along = |after: f64| -> Vec<Comparison> {
            (0..23).map(|i| scored(i, i + 1, 2., after)).collect()
        };
        let growing = |i: usize| 3. + 0.5 * i as f32;
        assert!(!handheld_selected(growing, &along(3.)));
        assert!(handheld_selected(growing, &along(1.)));
        // One rigid repair of the second half, contradicted across its start: vetoed.
        let half = |i: usize| if i < 12 { 0. } else { 6. };
        let across: Vec<_> = (6..12).map(|i| scored(i, i + 12, 1., 3.)).collect();
        assert!(!handheld_selected(half, &across));
    }

    /// A part turn: no distant pairs, frame 5 set aside by the shape, near pairs that all
    /// improve. `change` can spoil it; returns what `decide` left.
    fn part_turn(change: impl FnOnce(&mut Report, &mut Vec<Comparison>)) -> (Report, bool) {
        let mut left = None;
        full_return(|i| 3. + 0.5 * i as f32, |frames, r, mut pairs| {
            let mut r = r.clone();
            r.set_aside[5] = true;
            pairs.retain(|p| !p.distant);
            change(&mut r, &mut pairs);
            let mode = Some(TurntableMode::TurntableContinuous);
            let selected = decide(&mut r, frames, mode, &pairs, &[false; 32]);
            left = Some((r, selected));
        });
        left.unwrap()
    }

    fn refusal(r: &Report) -> &str {
        match &r.decision {
            Decision::Unchanged(why) => why,
            Decision::Changed => panic!("not refused"),
        }
    }

    #[test]
    fn a_turntable_pass_without_a_return_keeps_a_proven_correction() {
        let proposed: Vec<_> = (0..32).map(|i| pose(i as f32 * 1.5 + 3.)).collect();
        let (r, selected) = part_turn(|_, _| {});
        assert_eq!(r.decision, Decision::Changed);
        assert_eq!(r.poses, proposed);
        assert!(r.set_aside[5] && !selected);
        // The shape's own warning still refuses it.
        let (r, selected) = part_turn(|r, _| r.sparse_views = true);
        assert!(refusal(&r).contains("shape could not confirm"), "{}", refusal(&r));
        assert!(!r.moved && !r.set_aside[5] && !selected);
        // So do near pictures that get clearly worse along one stretch.
        let (r, selected) = part_turn(|_, pairs| worsen(pairs, 12..16));
        assert!(refusal(&r).contains("colour pictures did not confirm"), "{}", refusal(&r));
        assert!(!r.moved && !r.set_aside[5] && !selected);
    }

    #[test]
    fn a_refusal_by_the_pictures_names_the_pictures() {
        full_return(|i| 3. + 0.5 * i as f32, |frames, r, mut pairs| {
            worsen(&mut pairs, 12..16);
            assert!(!outcome(frames, r, &pairs).0);
            let why = refusal(r);
            assert!(why.contains("colour pictures did not confirm"), "{why}");
            assert!(!why.contains("shape could not confirm"), "{why}");
        });
    }

    /// A turntable part turn of `n` frames without a return, seen 300 mm in front of the
    /// scanner. The frames in `slid` are proposed 6 degrees off, all alike. Every other near
    /// pair reads the same before and after; `seam` pairs cross into the slid frames.
    fn slid_part_turn(
        n: usize,
        slid: std::ops::Range<usize>,
        seam: &[(f64, f64)],
    ) -> (Report, Vec<Transform>) {
        let data: Vec<_> = (0..n as u64)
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
        r.poses = (0..n)
            .map(|i| pose(i as f32 + if slid.contains(&i) { 6. } else { 0. }))
            .collect();
        r.set_aside = vec![false; n];
        r.sparse_views = false;
        let proposed = r.poses.clone();
        let mut pairs: Vec<_> = (0..n - 1)
            .filter(|&i| slid.contains(&i) == slid.contains(&(i + 1)))
            .map(|i| scored(i, i + 1, 0.5, 0.5))
            .collect();
        for (k, &(before, after)) in seam.iter().enumerate() {
            pairs.push(scored(slid.start - 1 - k % 2, slid.start + k / 2, before, after));
        }
        let mode = Some(TurntableMode::TurntableContinuous);
        assert!(!decide(&mut r, &frames, mode, &pairs, &vec![false; n]));
        (r, proposed)
    }

    const CANNOT_CHECK: &str = "colour pictures could not check";

    #[test]
    fn pairs_that_cannot_see_a_move_do_not_outvote_those_across_its_seam() {
        // A last quarter slid as one, and a short run of 6 frames in a longer pass.
        for (n, slid) in [(32, 24..32), (160, 80..86)] {
            let (r, _) = slid_part_turn(n, slid.clone(), &[(0.5, 5.); 3]);
            let why = refusal(&r);
            assert!(why.contains("colour pictures did not confirm"), "{slid:?}: {why}");
            assert!(!r.moved && r.free.is_empty(), "{slid:?}");
        }
    }

    #[test]
    fn a_turntable_move_the_pictures_cannot_check_is_kept_and_said() {
        // No pair across the seam, and two that contradict: too few to refuse the shape.
        for seam in [&[][..], &[(0.5, 5.); 2]] {
            let (r, proposed) = slid_part_turn(32, 24..32, seam);
            assert_eq!(r.decision, Decision::Changed);
            assert_eq!(r.poses, proposed);
            assert!(r.free.iter().any(|l| l.contains(CANNOT_CHECK)), "{:?}", r.free);
        }
        // Three that agree have checked it.
        let (r, proposed) = slid_part_turn(32, 24..32, &[(5., 0.5); 3]);
        assert_eq!(r.poses, proposed);
        assert!(r.free.is_empty(), "{:?}", r.free);
    }

    #[test]
    fn one_or_two_pictures_that_contradict_a_handheld_move_refuse_it() {
        let mut turns = [0.; 24];
        turns[12] = 8.;
        handheld_case(&turns, |_| 0, |frames, r, large| {
            let take = |seeing: &[(f64, f64)]| {
                let mut pairs: Vec<_> = (0..5).map(|i| scored(i, i + 1, 1., 1.)).collect();
                for (k, &(before, after)) in seeing.iter().enumerate() {
                    pairs.push(scored(11 + k, 12 + k, before, after));
                }
                handheld(frames, r, &pairs, large)[12]
            };
            assert!(!take(&[(0.5, 5.); 2]));
            assert!(!take(&[(0.5, 5.)]));
            // One against one, or a difference within the noise, decides nothing.
            assert!(take(&[(0.5, 5.), (5., 0.5)]));
            assert!(take(&[(0.2, 0.28); 2]));
        });
    }

    #[test]
    fn one_picture_judges_the_placement_that_is_really_left() {
        // Frames 4..8 and 12 move. The first run is refused by its own pictures; the pair
        // that reads well with both moved reads badly with frame 12 moved alone.
        let mut turns = [0.; 24];
        turns[4..8].fill(5.);
        turns[12] = 8.;
        handheld_case(&turns, |_| 0, |frames, r, large| {
            let mut pairs: Vec<_> = (0..3).map(|k| scored(3 - k, 4 + k, 1., 3.)).collect();
            pairs.push(Comparison {
                move_a: 3.,
                move_b: 5.,
                ..scored(6, 12, 1., 0.5)
            });
            let take = handheld(frames, r, &pairs, large);
            assert!(!take[4] && !take[12]);
        });
    }

    #[test]
    fn large_handheld_move_needs_coverage_even_with_good_pairs_at_one_end() {
        example(24, |frames, r| {
            // A correction that grows along the pass: the pictures can see it.
            r.poses = (0..24).map(|i| pose(i as f32 + 3. + 0.5 * i as f32)).collect();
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
            let group = r.groups.iter().find(|g| g.frames.contains(&10)).unwrap();
            // Counted on the card with the frames that kept their place.
            assert!(group.stayed_where_stored(), "{:?}", group.verdict);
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
