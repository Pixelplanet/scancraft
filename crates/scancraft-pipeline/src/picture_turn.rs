//! The turn of a turntable part as its colour pictures show it, held against the turn of the pass's
//! poses (Hybrid HD, open-issues 4.29; `docs/reports/2026-12-31-background-notice-hybrid.md`).
//!
//! A print on the part that is seen in two pictures, with measured depth in both, is a set of point
//! pairs in the scanner's frame. When they agree on one rigid motion, that motion is the part's own,
//! whatever the tracker says. A pass that follows something that stands still turns less than
//! its pictures. The proof is only taken from what a turntable can do: one rotation about one axis
//! that passes near the part, always the same way round, over several intervals. Nothing is assumed about
//! the speed, and an interval that proves nothing says nothing.
//!
//! What moves without the part (a hand, somebody walking past) does not turn about such an axis;
//! a pass whose pose explains a fair share of the moving print is never doubted.

use glam::{Quat, Vec2, Vec3};
use scancraft_color::features::Feature;
use scancraft_core::Transform;
use scancraft_slam::kabsch::kabsch_align;

/// A pair has moved from this far on, in the picture and in space.
const MOVED_PX: f32 = 2.0;
const MOVED_MM: f32 = 0.8;
/// Pairs that agree on a motion, and the share of all moved pairs they must be.
const MIN_PAIRS: usize = 12;
const MIN_SHARE: f32 = 0.6;
/// How far a pair may be from the common motion, mm (depth noise and half a pixel of the picture).
const FITS_MM: f32 = 1.2;
/// An interval is judged once the pictures turned this far; below it the next picture is held
/// against the same reference.
pub const JUDGED_DEG: f32 = 4.0;
/// More than this between two pictures is not one interval.
const MAX_INTERVAL_DEG: f32 = 30.0;
/// The axis passes within this of the pairs' middle (a platter's part turns about an axis near it).
const AXIS_NEAR_MM: f32 = 150.0;
/// A turn moves nothing along its axis: at most this much per interval, mm.
const ALONG_AXIS_MM: f32 = 2.5;
/// The pose agrees with an interval up to this much, degrees or share of the turn.
const AGREES_DEG: f32 = 0.6;
const AGREES_SHARE: f32 = 0.2;
/// ... and contradicts it from this share of the turn on, when it explains hardly any of the pairs.
const AGAINST_SHARE: f32 = 0.35;
const EXPLAINED_SHARE: f32 = 0.3;
/// A pair is explained when the poses put it this close, as a share of how far it moved.
const EXPLAINED_OF_MOTION: f32 = 0.35;

/// A picture's features with what the frame measured at them.
#[derive(Clone)]
pub struct View {
    pub features: Vec<Feature>,
    pub pixels: Vec<Vec2>,
    /// The scanner-frame point at each feature, where the depth image has one in the scan's range.
    pub points: Vec<Option<Vec3>>,
    /// World (of the part) <- scanner, as tracked.
    pub pose: Transform,
    pub at_ms: u64,
    /// The scanner's own attitude, if it has a motion sensor.
    pub attitude: Option<Quat>,
}

/// One interval's turn: from `reference` to the later picture.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Turn {
    /// Rotation vector of the part in the scanner's frame, degrees: what the pictures show.
    pub pictures: Vec3,
    /// The same of the poses.
    pub poses: Vec3,
    /// A point of the pictures' axis, in the scanner's frame.
    pub axis_point: Vec3,
    pub pairs: usize,
    /// Share of the moved pairs that the poses explain.
    pub explained: f32,
}

/// What an interval says.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Interval {
    /// Too little to go by.
    Nothing,
    /// The pictures turn too little yet (`Some`: this many degrees): hold on to the reference.
    Wait(Option<f32>),
    Agrees(Turn),
    Against(Turn),
    /// Neither.
    Between(Turn),
}

/// Index pairs (later, reference) whose features match.
pub type Pairs = [(usize, usize)];

/// Judges one interval.
pub fn judge(reference: &View, now: &View, pairs: &Pairs) -> Interval {
    let moved: Vec<(Vec3, Vec3)> = pairs
        .iter()
        .filter(|&&(i, j)| (now.pixels[i] - reference.pixels[j]).length() >= MOVED_PX)
        .filter_map(|&(i, j)| Some((reference.points[j]?, now.points[i]?)))
        .filter(|(a, b)| a.distance(*b) >= MOVED_MM)
        .collect();
    let measured = pairs.iter().filter(|&&(i, j)| now.points[i].is_some() && reference.points[j].is_some()).count();
    if moved.len() < MIN_PAIRS {
        // (A part that stands still: nothing moves, and nothing is wrong.)
        return if measured >= MIN_PAIRS { Interval::Wait(None) } else { Interval::Nothing };
    }
    // A scanner that was moved itself shows the whole room turning.
    if let (Some(a), Some(b)) = (reference.attitude, now.attitude) {
        if a.angle_between(b).to_degrees() > 1.0 {
            return Interval::Nothing;
        }
    }
    let Some((rotation, shift, fitting)) = common_motion(&moved) else { return Interval::Nothing };
    if fitting.len() < MIN_PAIRS || (fitting.len() as f32) < MIN_SHARE * moved.len() as f32 {
        return Interval::Nothing;
    }
    let pictures = degrees(rotation);
    let angle = pictures.length();
    if angle < JUDGED_DEG {
        return Interval::Wait(Some(angle));
    }
    if angle > MAX_INTERVAL_DEG {
        return Interval::Nothing;
    }
    let axis = pictures / angle;
    let middle = fitting.iter().map(|&k| moved[k].0).sum::<Vec3>() / fitting.len() as f32;
    let Some(axis_point) = axis_near(axis, angle.to_radians(), rotation, shift, middle) else { return Interval::Nothing };
    // The part's motion in the scanner's frame as the poses have it: world is the part.
    let back = compose(&now.pose.inverse(), &reference.pose);
    let explains = |(a, b): &&(Vec3, Vec3)| back.transform_point3(*a).distance(*b) <= (EXPLAINED_OF_MOTION * a.distance(*b)).clamp(0.5, FITS_MM);
    let explained = moved.iter().filter(explains).count() as f32 / moved.len() as f32;
    let turn = Turn { pictures, poses: degrees(back.rotation), axis_point, pairs: fitting.len(), explained };
    if turn.off() <= AGREES_DEG.max(AGREES_SHARE * angle) {
        Interval::Agrees(turn)
    } else if turn.behind() >= AGAINST_SHARE * angle && explained <= EXPLAINED_SHARE {
        Interval::Against(turn)
    } else {
        Interval::Between(turn)
    }
}

impl Turn {
    pub fn degrees(&self) -> f32 {
        self.pictures.length()
    }

    pub fn axis(&self) -> Vec3 {
        self.pictures.normalize_or_zero()
    }

    /// How far the two turns are apart, degrees.
    pub fn off(&self) -> f32 {
        (self.pictures - self.poses).length()
    }

    /// How far the poses stay behind the pictures in this interval, degrees about the pictures' axis
    /// (negative: they turn further).
    pub fn behind(&self) -> f32 {
        self.degrees() - self.poses.dot(self.axis())
    }

    /// Whether `self` can be the same turntable as `other`, turning the same way.
    pub fn same_table(&self, other: &Turn) -> bool {
        // An axis from a small turn is known less well across the line of sight; 30 degrees and 40 mm.
        let axis = (self.axis() + other.axis()).normalize_or_zero();
        self.axis().dot(other.axis()) > 0.86 && (self.axis_point - other.axis_point).reject_from_normalized(axis).length() < 40.0
    }
}

/// The rigid motion most pairs agree on, with the pairs that do.
fn common_motion(pairs: &[(Vec3, Vec3)]) -> Option<(Quat, Vec3, Vec<usize>)> {
    let fits = |q: Quat, t: Vec3| -> Vec<usize> { (0..pairs.len()).filter(|&k| (q * pairs[k].0 + t).distance(pairs[k].1) <= FITS_MM).collect() };
    let fit = |of: &[usize]| {
        let (a, b): (Vec<Vec3>, Vec<Vec3>) = of.iter().map(|&k| pairs[k]).unzip();
        kabsch_align(&a, &b)
    };
    let mut best: Vec<usize> = Vec::new();
    // (Always the same draws: a replay decides as the live pass did.)
    let mut state = 0x9E37_79B9_7F4A_7C15u64;
    let mut draw = || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        (state >> 16) as usize % pairs.len()
    };
    for _ in 0..80 {
        let k = [draw(), draw(), draw()];
        let [a, b, c] = k.map(|k| pairs[k].0);
        // Three points close together, or in a line, say nothing about a turn.
        if (b - a).cross(c - a).length() < 100.0 {
            continue;
        }
        let Some((q, t)) = fit(&k) else { continue };
        let own = fits(q, t);
        if own.len() > best.len() {
            best = own;
        }
    }
    let (mut q, mut t) = fit(&best)?;
    for _ in 0..2 {
        let own = fits(q, t);
        if own.len() < 3 {
            return None;
        }
        (q, t) = fit(&own)?;
        best = own;
    }
    Some((q, t, best))
}

/// A point of the axis `p -> rotation * p + shift` turns about, near `middle`; `None` if it is not a turn
/// about an axis near there.
fn axis_near(axis: Vec3, angle: f32, rotation: Quat, shift: Vec3, middle: Vec3) -> Option<Vec3> {
    let step = rotation * middle + shift - middle;
    if step.dot(axis).abs() > ALONG_AXIS_MM {
        return None;
    }
    let across = step.reject_from_normalized(axis);
    let to_axis = 0.5 * across + axis.cross(across) * (0.5 / (0.5 * angle).tan());
    (to_axis.length() <= AXIS_NEAR_MM).then_some(middle + to_axis)
}

/// A rotation as its axis times degrees.
fn degrees(q: Quat) -> Vec3 {
    q.normalize().to_scaled_axis() * (180.0 / std::f32::consts::PI)
}

fn compose(a: &Transform, b: &Transform) -> Transform {
    Transform::from_rotation_translation((a.rotation * b.rotation).normalize(), a.rotation * b.translation + a.translation)
}

/// The alarm: this many contradicting intervals of one table in a row (none that agrees between them),
/// this much turn in the pictures, and the poses this far behind, in degrees and as a share.
const ALARM_INTERVALS: usize = 3;
const ALARM_TURN_DEG: f32 = 10.0;
const ALARM_BEHIND_DEG: f32 = 5.0;
const ALARM_BEHIND_SHARE: f32 = 0.4;
/// Intervals older than this no longer count.
const RUN_WINDOW_MS: u64 = 20_000;
/// A reference is given up after this long: a print is not recognised for ever.
const MAX_AGE_MS: u64 = 10_000;
/// Poses are proven once pictures and poses agreed over this much turn without a break: ...
pub const PROVEN_DEG: f32 = 8.0;
/// ... the first time over this much, since a pass that starts wrong can agree for a moment.
const FIRST_PROVEN_DEG: f32 = 30.0;
/// Between two pictures, ms of device time.
const GAP_SHORT_MS: u64 = 150;
const GAP_LONG_MS: u64 = 1000;

/// What the pictures say about the poses after a frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Said {
    Nothing,
    /// An interval contradicts the poses; not enough for the alarm.
    Doubt,
    /// Pictures and poses turn alike, for this many degrees without a break; `proven`: long enough to
    /// keep what was fused.
    Agrees { degrees: f32, proven: bool },
    /// The poses stay behind the pictures, by this much over the last intervals.
    Behind { degrees: f32 },
}

/// Follows the turn of a pass's pictures beside that of its poses.
#[derive(Default)]
pub struct PictureTurn {
    reference: Option<View>,
    against: Vec<(u64, Turn)>,
    agreed_deg: f32,
    proven: bool,
    /// How long until the next picture is worth a look.
    pub gap_ms: u64,
}

impl PictureTurn {
    /// Starts over (the pass did).
    pub fn restart(&mut self) {
        *self = Self::default();
    }

    /// `pairs(reference, now)` matches the features of two pictures.
    pub fn observe(&mut self, now: View, pairs: impl Fn(&View, &View) -> Vec<(usize, usize)>) -> Said {
        self.gap_ms = GAP_SHORT_MS;
        let Some(reference) = self.reference.take() else {
            self.reference = Some(now);
            return Said::Nothing;
        };
        let age = now.at_ms.saturating_sub(reference.at_ms);
        let interval = judge(&reference, &now, &pairs(&reference, &now));
        log::trace!("picture turn over {age} ms: {interval:?}");
        if let Interval::Wait(turned) = interval {
            // Look again when the part should have turned far enough.
            self.gap_ms = match turned {
                Some(deg) if deg > 0.3 => ((age as f32 * (1.1 * JUDGED_DEG - deg) / deg) as u64).clamp(GAP_SHORT_MS, GAP_LONG_MS),
                _ => 2 * GAP_SHORT_MS,
            };
            self.reference = Some(if age > MAX_AGE_MS { now } else { reference });
            return Said::Nothing;
        }
        let at_ms = now.at_ms;
        self.reference = Some(now);
        match interval {
            Interval::Agrees(turn) => {
                self.against.clear();
                self.agreed_deg += turn.degrees();
                self.proven |= self.agreed_deg >= FIRST_PROVEN_DEG;
                self.gap_ms = ((age as f32 * JUDGED_DEG * 1.1 / turn.degrees()) as u64).clamp(GAP_SHORT_MS, GAP_LONG_MS);
                Said::Agrees { degrees: self.agreed_deg, proven: self.proven && self.agreed_deg >= PROVEN_DEG }
            }
            Interval::Against(turn) => {
                self.agreed_deg = 0.0;
                self.gap_ms = ((age as f32 * JUDGED_DEG * 1.1 / turn.degrees()) as u64).clamp(GAP_SHORT_MS, GAP_LONG_MS);
                self.against.retain(|(at, other)| at_ms.saturating_sub(*at) <= RUN_WINDOW_MS && turn.same_table(other));
                self.against.push((at_ms, turn));
                let turned: f32 = self.against.iter().map(|(_, t)| t.degrees()).sum();
                let behind: f32 = self.against.iter().map(|(_, t)| t.behind()).sum();
                if self.against.len() >= ALARM_INTERVALS && turned >= ALARM_TURN_DEG && behind >= ALARM_BEHIND_DEG && behind >= ALARM_BEHIND_SHARE * turned {
                    self.against.clear();
                    Said::Behind { degrees: behind }
                } else {
                    Said::Doubt
                }
            }
            Interval::Between(turn) => {
                self.agreed_deg = 0.0;
                // (Also poses that ran ahead or jumped: no alarm, but nothing to build on either.)
                if turn.off() >= AGAINST_SHARE * turn.degrees() { Said::Doubt } else { Said::Nothing }
            }
            _ => Said::Nothing,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const AXIS: Vec3 = Vec3::new(10.0, 320.0, -40.0);

    /// The scanner's view of a print on a part at `part` (scanner <- part at rest), tracked at `pose`.
    fn view(at_ms: u64, part: Transform, pose: Transform) -> View {
        let points: Vec<Vec3> = (0..40)
            .map(|k| {
                let (a, z) = (k as f32 * 2.4, (k % 7) as f32 * 9.0 - 30.0);
                part.transform_point3(AXIS + Vec3::new(35.0 * a.cos(), 35.0 * a.sin(), z))
            })
            .collect();
        View {
            features: Vec::new(),
            pixels: points.iter().map(|p| Vec2::new(900.0 * p.x / p.y, -900.0 * p.z / p.y)).collect(),
            points: points.into_iter().map(Some).collect(),
            pose,
            at_ms,
            attitude: Some(Quat::IDENTITY),
        }
    }

    /// A turn about the platter's axis.
    fn turned(deg: f32) -> Transform {
        let q = Quat::from_rotation_z(deg.to_radians());
        Transform::from_rotation_translation(q, AXIS - q * AXIS)
    }

    /// What a pass of these part angles says whose poses are at those: every 100 ms.
    fn say(steps: impl Iterator<Item = (Transform, Transform)>) -> Vec<Said> {
        let mut turn = PictureTurn::default();
        let mut looked = None;
        steps
            .enumerate()
            .filter_map(|(k, (part, posed))| {
                let at = k as u64 * 100;
                if looked.is_some_and(|l| at < l + turn.gap_ms) {
                    return None;
                }
                looked = Some(at);
                Some(turn.observe(view(at, part, posed.inverse()), |a, _| (0..a.pixels.len()).map(|i| (i, i)).collect()))
            })
            .collect()
    }
    fn behind(said: &[Said]) -> usize {
        said.iter().filter(|s| matches!(s, Said::Behind { .. })).count()
    }

    #[test]
    fn poses_that_turn_with_the_print_are_proven() {
        // Uneven, with a stop: no speed is assumed.
        let angle = |k: u32| (0..k).map(|j| if (20..40).contains(&j) { 0.0 } else { 0.4 + 0.3 * (j as f32 * 0.3).sin() }).sum::<f32>();
        let said = say((0..150).map(|k| (turned(angle(k)), turned(angle(k)))));
        assert!(said.iter().all(|s| !matches!(s, Said::Doubt | Said::Behind { .. })), "{said:?}");
        assert!(said.iter().any(|s| matches!(s, Said::Agrees { proven: true, .. })));
        // Nor does a small error of the poses matter: a tenth of the turn.
        let said = say((0..150).map(|k| (turned(angle(k)), turned(0.9 * angle(k)))));
        assert!(said.iter().all(|s| !matches!(s, Said::Doubt | Said::Behind { .. })), "{said:?}");
    }

    #[test]
    fn poses_that_stay_behind_the_print_are_told() {
        for share in [0.0, 0.45] {
            for way in [1.0, -1.0] {
                let said = say((0..60).map(|k| (turned(way * 0.42 * k as f32), turned(way * share * 0.42 * k as f32))));
                assert!(behind(&said) >= 1, "at {share} of the turn: {said:?}");
            }
        }
    }

    #[test]
    fn what_is_no_turning_table_says_nothing() {
        // A hand goes by (the part and the poses stand still).
        let by = |k: u32| Transform::from_translation(Vec3::new(k as f32 * 3.0, 0.0, 0.0));
        assert_eq!(behind(&say((0..60).map(|k| (by(k), Transform::default())))), 0);
        // It turns to and fro.
        let fro = |k: u32| turned(8.0 * (k as f32 * 0.35).sin());
        assert_eq!(behind(&say((0..60).map(|k| (fro(k), Transform::default())))), 0);
        // It turns about an axis far away.
        let far = |k: u32| {
            let (q, c) = (Quat::from_rotation_z((0.42 * k as f32).to_radians()), AXIS + Vec3::new(0.0, 400.0, 0.0));
            Transform::from_rotation_translation(q, c - q * c)
        };
        assert_eq!(behind(&say((0..60).map(|k| (far(k), Transform::default())))), 0);
        // Nothing moves.
        assert_eq!(behind(&say((0..60).map(|_| (turned(0.0), turned(0.0))))), 0);
    }

    /// The scanner itself was turned between the pictures: its motion sensor knows, the interval says nothing.
    #[test]
    fn a_scanner_that_was_turned_judges_nothing() {
        let (a, mut b) = (view(0, turned(0.0), Transform::default()), view(500, turned(6.0), Transform::default()));
        let pairs: Vec<_> = (0..40).map(|i| (i, i)).collect();
        assert!(matches!(judge(&a, &b, &pairs), Interval::Against(_)));
        b.attitude = Some(Quat::from_rotation_x(2f32.to_radians()));
        assert_eq!(judge(&a, &b, &pairs), Interval::Nothing);
    }

    /// A third of the matches is wrong or belongs to something else.
    #[test]
    fn the_common_motion_holds_with_wrong_matches_and_without_most_of_them_there_is_none() {
        let (a, b) = (view(0, turned(0.0), Transform::default()), view(500, turned(6.0), turned(6.0).inverse()));
        let mixed = |wrong: usize| (0..40).map(|i| (i, if i < wrong { (i + 11) % 40 } else { i })).collect::<Vec<_>>();
        let Interval::Agrees(turn) = judge(&a, &b, &mixed(12)) else { panic!("{:?}", judge(&a, &b, &mixed(12))) };
        assert!((turn.degrees() - 6.0).abs() < 0.2 && turn.axis_point.xy_distance(AXIS) < 3.0, "{turn:?}");
        assert_eq!(judge(&a, &b, &mixed(24)), Interval::Nothing);
    }

    trait Across {
        fn xy_distance(self, o: Vec3) -> f32;
    }
    impl Across for Vec3 {
        fn xy_distance(self, o: Vec3) -> f32 {
            (self - o).truncate().length()
        }
    }
}
