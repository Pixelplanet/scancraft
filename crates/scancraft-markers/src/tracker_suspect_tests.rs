//! Suspect mode ([`MarkerTrackerConfig::raw_suspect_line_pieces`]): the scenarios of the review of
//! 2026-12-22 (`docs/reports/2026-12-22-marker-suspects.md`), on hand-built detections. The aims,
//! in this order: no frame placed wrongly, no more lost frames than with the rules off, no false
//! marker in the map for good.

use super::tests::{hand_detection, ring, turned, AXIS, OFFSET};
use super::*;
use crate::constellation::tests::pose;
use crate::detect::tests::{blank, draw_ellipse, Lcg};
use crate::global::refine_map;
use scancraft_core::{IrImages, PinholeIntrinsics, StereoRig};

/// Triangulation noise, mm (uniform, +/-).
const NOISE: f32 = 0.06;

/// What the detector's line-piece rules do with a dot they distrust.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Mode {
    Off,
    Reject,
    Suspect,
}

/// One dot of a frame: world position, whether it moves along with the scanner (a line piece on an
/// edge), whether the rules distrust it.
#[derive(Clone, Copy)]
struct Dot {
    at: Vec3,
    slides: bool,
    suspect: bool,
}

fn sticker(at: Vec3, suspect: bool) -> Dot {
    Dot { at, slides: false, suspect }
}

fn piece(at: Vec3, suspect: bool) -> Dot {
    Dot { at, slides: true, suspect }
}

/// A generator whose first values do not depend on how close the seeds are.
fn rng(seed: u64) -> Lcg {
    let mut l = Lcg(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) ^ 0x5bd1_e995);
    for _ in 0..12 {
        l.next_f32();
    }
    l
}

fn config() -> MarkerTrackerConfig {
    MarkerTrackerConfig { right_cx_offset: Some(OFFSET), record_observations: true, ..Default::default() }
}

struct Run {
    tracker: MarkerTracker,
    /// Per frame: the error of its fixed pose, mm at a point 300 mm in front of the scanner.
    error: Vec<Option<f32>>,
    helpers: Vec<usize>,
}

impl Run {
    fn fixed(&self) -> usize {
        self.error.iter().flatten().count()
    }
    fn worst(&self) -> f32 {
        self.error.iter().flatten().fold(0.0, |a, e| a.max(*e))
    }
    /// Map markers nearer than 3 mm to `p`.
    fn mapped(&self, p: Vec3) -> usize {
        self.tracker.map().lock().unwrap().markers.iter().filter(|m| m.pos().distance(p) < 3.0).count()
    }
}

/// Runs a pass: the scanner is at `path(i)` in frame `i` (translation only) and sees `dots(i)`.
fn run(mode: Mode, frames: u64, seed: u64, path: impl Fn(u64) -> Vec3, mut dots: impl FnMut(u64) -> Vec<Dot>) -> Run {
    let mut tracker = MarkerTracker::new(config());
    let mut noise = rng(seed);
    let mut last = Transform::default();
    // The world is the sensor frame the map started in; the first fixed pose says where that is.
    let mut origin: Option<Transform> = None;
    let (mut error, mut helpers) = (Vec::new(), Vec::new());
    for i in 0..frames {
        let x = path(i);
        let truth = Transform::from_rotation_translation(glam::Quat::IDENTITY, x);
        let (mut world, mut flags) = (Vec::new(), Vec::new());
        for d in dots(i) {
            let mut r = || (noise.next_f32() - 0.5) * 2.0 * NOISE;
            let p = d.at + if d.slides { x } else { Vec3::ZERO } + Vec3::new(r(), r(), r());
            if mode != Mode::Reject || !d.suspect {
                world.push(p);
                flags.push(mode == Mode::Suspect && d.suspect);
            }
        }
        let (f, d) = hand_detection(&world, &truth, i, &flags);
        let hint = tracker.estimate_detected(&f, d, &last).filter(|h| h.kind == HintKind::Fixed);
        helpers.push(if hint.is_some() { tracker.report().helpers } else { 0 });
        error.push(hint.map(|h| {
            last = h.pose;
            let o = *origin.get_or_insert_with(|| compose(&truth, &h.pose.inverse()));
            let q = Vec3::new(80.0, 300.0, 0.0);
            o.transform_point3(h.pose.transform_point3(q)).distance(truth.transform_point3(q))
        }));
    }
    Run { tracker, error, helpers }
}

/// `n` stickers in two rows along +X, 33 mm apart.
fn stickers(n: usize) -> Vec<Vec3> {
    let mut l = Lcg(11);
    (0..n).map(|k| Vec3::new(33.0 * k as f32 + l.next_f32() * 9.0, 300.0 + l.next_f32() * 7.0, (if k % 2 == 0 { 40.0 } else { -40.0 }) + l.next_f32() * 9.0)).collect()
}

/// `n` line pieces along one edge, or along two (not on one line).
fn pieces(n: usize, two_edges: bool) -> Vec<Vec3> {
    (0..n)
        .map(|k| {
            let z = match two_edges {
                false => 5.0 + 3.0 * k as f32,
                true if k % 2 == 0 => 15.0,
                true => -14.0,
            };
            Vec3::new(30.0 + 19.0 * k as f32, 284.0, z)
        })
        .collect()
}

/// Review H1: 4 trusted and 4 suspect real stickers in frame 0, one or two of the trusted hidden
/// from frame 2 on. The first map holds the four trusted ones; the others help as dots outside
/// the map. (Commit beb811c kept 320, 20, 20 and 20 of these 400 frames.)
#[test]
fn h1_hidden_first_map_stickers_do_not_lose_the_pass() {
    let w = stickers(8);
    for (hidden, always) in [(1, false), (1, true), (2, false), (2, true)] {
        for seed in 0..10 {
            let r = run(Mode::Suspect, 40, seed, |i| Vec3::X * 2.0 * i as f32, |i| {
                (0..8).filter(|&k| k >= hidden || i < 2).map(|k| sticker(w[k], k >= 4 && (always || i % 2 == 0))).collect()
            });
            assert_eq!(r.fixed(), 40, "{hidden} hidden, always suspect {always}, seed {seed}: {:?}", r.error);
            assert!(r.worst() < 0.5, "{hidden} hidden, always suspect {always}, seed {seed}: {} mm", r.worst());
            assert!(!always || r.helpers[2..].iter().filter(|h| **h > 0).count() >= 30, "helpers carried the pose: {:?}", r.helpers);
        }
    }
}

/// Review M1: 3 trusted stickers and 5 line pieces in frame 0, 8 trusted stickers from frame 1 on.
/// The pieces must not make the first map: the pass would stand still with them.
#[test]
fn m1_the_first_map_waits_for_trusted_markers() {
    let (w, p) = (stickers(8), pieces(5, false));
    for seed in 0..10 {
        let r = run(Mode::Suspect, 40, seed, |i| Vec3::X * 1.5 * i as f32, |i| {
            w.iter().take(if i == 0 { 3 } else { 8 }).map(|p| sticker(*p, false)).chain(p.iter().map(|p| piece(*p, true))).collect()
        });
        assert!(r.fixed() >= 38 && r.worst() < 0.5, "seed {seed}: {} fixed, {} mm", r.fixed(), r.worst());
        assert_eq!(r.tracker.map().lock().unwrap().len(), 8, "seed {seed}: the stickers only");
        assert!(r.tracker.founded_markers().iter().all(|f| f.trusted_sightings >= 1));
    }
}

/// M1, the other end: with two trusted stickers and nothing but suspect dots the pass never
/// starts (they may be line pieces); with three it does after the wait, helpers being the fourth.
#[test]
fn m1_a_first_map_needs_three_trusted_markers() {
    let w = stickers(8);
    for (trusted, starts) in [(2, false), (3, true)] {
        let r = run(Mode::Suspect, 40, 1, |i| Vec3::X * 0.5 * i as f32, |_| (0..8).map(|k| sticker(w[k], k >= trusted)).collect());
        assert_eq!(r.fixed() > 0, starts, "{trusted} trusted: {:?}", r.error);
        assert!(r.worst() < 0.5, "{} mm", r.worst());
        if starts {
            assert!(r.fixed() >= 25, "{} fixed", r.fixed());
            assert_eq!(r.tracker.map().lock().unwrap().len(), 3);
        }
    }
}

/// A held or standing scanner over a turntable (2 degrees per frame): `turning` and `table`
/// markers and `carried` line pieces, sensor frame of frame 0. Region: the turntable's top.
fn turntable(frames: u64, table: &[Vec3], carried: &[Vec3], suspect_pieces: bool, scanner: impl Fn(u64) -> Vec3) -> (MarkerTracker, usize) {
    let turning = ring(3, 6, 300.0, 20.0, 60.0, &[]);
    let region = CarrierRegion { normal: -Vec3::Y, offset: -300.0, center: Vec3::new(AXIS.x, 300.0, 0.0), radius_mm: 90.0, height_mm: 80.0, plane_tol_mm: 3.0 };
    let mut tracker = MarkerTracker::new(config());
    tracker.enable_turntable_split();
    let mut last = Transform::default();
    let mut fixed = 0;
    for i in 0..frames {
        let x = scanner(i);
        let turn = turned(2.0 * i as f32);
        let sensor: Vec<Vec3> = turning.iter().map(|p| turn.transform_point3(*p) - x).chain(table.iter().map(|p| *p - x)).chain(carried.iter().copied()).collect();
        let flags: Vec<bool> = (0..sensor.len()).map(|k| suspect_pieces && k >= turning.len() + table.len()).collect();
        tracker.set_turntable_region((i == 0).then_some(region));
        let (f, d) = hand_detection(&sensor, &Transform::default(), i, &flags);
        if let Some(h) = tracker.estimate_detected(&f, d, &last) {
            last = h.pose;
            fixed += usize::from(h.kind == HintKind::Fixed);
        }
    }
    (tracker, fixed)
}

/// Review M2: line pieces below the turntable's top are no table markers, and in a held pass they
/// do not say that the scanner stands still.
#[test]
fn m2_line_pieces_do_not_make_the_scene_map() {
    let carried: Vec<Vec3> = (0..5).map(|k| Vec3::new(-40.0 + 45.0 * k as f32, 312.0, if k % 2 == 0 { 75.0 } else { 92.0 })).collect();
    let still = |_: u64| Vec3::ZERO;
    let (t, fixed) = turntable(20, &[], &carried, true, still);
    assert_eq!((t.scene_markers().len(), fixed), (0, 20), "no scene map of line pieces");
    assert_eq!(turntable(20, &[], &carried, false, still).0.scene_markers().len(), 5, "control: unflagged they make one");

    let table = ring(12, 5, 310.0, 95.0, 125.0, &[]);
    let held = |i: u64| Vec3::new(2.0 * i as f32, 0.0, 0.0);
    let (t, fixed) = turntable(20, &table, &carried, true, held);
    let moved = t.scene_motion().map(|m| m.translation).unwrap_or_default();
    // (1 mm short: the scene's positions average the first frames, with or without pieces.)
    let without = turntable(20, &table, &[], true, held).0.scene_motion().map(|m| m.translation).unwrap_or_default();
    assert!(moved.distance(held(19)) < 1.5 && moved.distance(without) < 0.01, "the scanner moved 38 mm, the scene says {moved:?}, without pieces {without:?}");
    assert_eq!((t.scene_markers().len(), fixed), (5, 20), "the table's stickers are the scene");
}

/// Review M2: suspect dots make no turntable region either. Five of them on a plane 50 mm above the
/// turntable's stickers look like a second marker layer.
#[test]
fn m2_suspect_dots_make_no_turntable_region() {
    let top = ring(3, 6, 300.0, 35.0, 85.0, &[]);
    let above = ring(4, 5, 250.0, 0.0, 40.0, &top);
    let region = |suspect: bool| {
        let mut t = MarkerTracker::new(config());
        t.enable_turntable_split();
        let flags: Vec<bool> = (0..11).map(|k| suspect && k >= 6).collect();
        let (f, d) = hand_detection(&[top.clone(), above.clone()].concat(), &Transform::default(), 0, &flags);
        assert_eq!(t.estimate_detected(&f, d, &Transform::default()).map(|h| h.kind), Some(HintKind::Fixed));
        t.report().split.is_some_and(|s| s.region)
    };
    assert_eq!((region(true), region(false)), (false, true));
}

/// Review M3: suspect sightings of a map marker (a line piece next to a hidden sticker) neither
/// move nor remove it, live and in the refinement that captures a marker map. (Commit beb811c:
/// 1.57 mm, 3.15 mm, and the marker removed.)
#[test]
fn m3_suspect_sightings_neither_move_nor_remove_a_map_marker() {
    let w = stickers(8);
    let hidden = 3;
    for (trusted, suspect, off) in [(9u64, 30u64, 2.0f32), (9, 30, 4.0), (9, 11, 1.2), (3, 60, 1.5)] {
        let mut r = run(Mode::Suspect, trusted + suspect, 5, |i| Vec3::X * 0.8 * i as f32, |i| {
            (0..8).map(|k| if k == hidden && i >= trusted { sticker(w[k] + Vec3::X * off, true) } else { sticker(w[k], false) }).collect()
        });
        assert_eq!(r.fixed() as u64, trusted + suspect);
        let mut map = r.tracker.map().lock().unwrap().clone();
        let error = |map: &MarkerMap| map.markers.iter().map(|m| m.pos().distance(w[hidden])).fold(f32::MAX, f32::min);
        assert!(error(&map) < 0.3, "{trusted} + {suspect} at {off} mm, live: {} mm", error(&map));
        let observations = r.tracker.observations();
        let report = refine_map(&mut map, &mut observations.lock().unwrap(), 2, 50);
        assert!(error(&map) < 0.5, "{trusted} + {suspect} at {off} mm, refined: {} mm, {report:?}", error(&map));
        assert_eq!((map.len(), report.pruned), (8, 0));
        r.tracker.restart_map();
        assert!(r.tracker.standing.is_empty() && r.tracker.helpers.is_empty());
    }
}

/// Review M4: a false dot trusted once in many frames, or in one of four while the scanner stands
/// still, never joins the map; suspect sightings do not keep its candidate alive. (Commit beb811c
/// let one in 12 join at frame 61 and one in 20 at frame 101.)
#[test]
fn m4_suspect_sightings_do_not_keep_a_false_candidate_alive() {
    let false_dot = Vec3::new(70.0, 284.0, 5.0);
    for (every, speed) in [(12u64, 1.2f32), (20, 1.2), (4, 0.0), (12, 0.0)] {
        for in_view in [5, 6] {
            let w = stickers(in_view);
            let r = run(Mode::Suspect, 160, every, |i| Vec3::X * speed * i as f32, |i| {
                w.iter().map(|p| sticker(*p, false)).chain([sticker(false_dot, i % every != 1)]).collect()
            });
            assert_eq!((r.mapped(false_dot), r.fixed()), (0, 160), "trusted in one of {every} frames, {speed} mm/frame, {in_view} stickers");
            assert!(r.worst() < 0.5);
        }
    }
}

/// A strip of stickers, about 6 in view, each suspect in a share of its frames.
fn strip(mode: Mode, share: f32, speed: f32, seed: u64, sliding: &[Vec3], luck: f32) -> Run {
    let w = stickers(60);
    let (mut flags, mut trusted) = (rng(seed + 1000), rng(seed + 2000));
    run(mode, 240, seed, |i| Vec3::X * speed * i as f32, |i| {
        let x = speed * i as f32;
        w.iter()
            .filter(|p| (p.x - x - 100.0).abs() <= 100.0)
            .map(|p| sticker(*p, flags.next_f32() < share))
            .chain(sliding.iter().map(|p| piece(*p, trusted.next_f32() >= luck)))
            .collect()
    })
}

/// Review M5: few stickers in view, half of the sightings suspect, a moving scanner: nearly every
/// frame keeps its pose and none is wrong. (Commit beb811c: 0 of 2400.) With three in four suspect
/// the first aim wins: frames are lost, more are kept than with the suspects rejected.
#[test]
fn m5_few_stickers_in_view_keep_their_poses() {
    let sum = |mode, share| {
        (0..10).fold(0, |n, seed| {
            let r = strip(mode, share, 3.0, seed, &[], 0.0);
            assert!(r.worst() < 2.0, "{mode:?}, share {share}, seed {seed}: {} mm", r.worst());
            if std::env::var("TRACE").is_ok() {
                eprintln!("{mode:?} {share} seed {seed}: {} fixed, worst {:.2} mm", r.fixed(), r.worst());
            }
            n + r.fixed()
        })
    };
    let half = sum(Mode::Suspect, 0.5);
    assert_eq!(sum(Mode::Off, 0.5), 2400);
    assert!(half >= 2280, "half suspect: {half} of 2400");
    let (most, rejected) = (sum(Mode::Suspect, 0.75), sum(Mode::Reject, 0.75));
    assert!(most > rejected && most >= 960, "three in four suspect: {most} of 2400, rejected {rejected}");
}

/// M5 and aim 1 together: a strip with three in four sightings suspect and five line pieces.
/// Commit beb811c placed 208 of 2400 frames rightly here, and 1870 wrongly (two edges).
#[test]
fn m5_few_stickers_among_line_pieces_keep_right_poses() {
    for two_edges in [false, true] {
        let mut right = 0;
        for seed in 0..10 {
            let r = strip(Mode::Suspect, 0.75, 3.0, seed, &pieces(5, two_edges), 0.08);
            assert!(r.worst() < 2.0, "two edges {two_edges}, seed {seed}: {} mm", r.worst());
            right += r.fixed();
        }
        assert!(right >= 480, "two edges {two_edges}: {right} of 2400");
    }
}

/// Second review, 1 and 4: other sticker layouts than [`stickers`], per seed.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Layout {
    /// Side by side in two rows, 33 mm apart, 8 mm jitter: a part of the map looks like the next.
    Pairs,
    Random,
}

fn layout(n: usize, seed: u64, kind: Layout) -> Vec<Vec3> {
    let mut l = rng(seed + 500);
    let mut r = |size: f32| l.next_f32() * size;
    (0..n)
        .map(|k| match kind {
            Layout::Pairs => Vec3::new(33.0 * (k / 2) as f32 + r(8.0), 300.0 + r(8.0), (if k % 2 == 0 { 40.0 } else { -40.0 }) + r(8.0)),
            Layout::Random => Vec3::new(33.0 * k as f32 + r(30.0), 290.0 + r(20.0), r(130.0) - 65.0),
        })
        .collect()
}

/// A strip of `kind`, stickers within `width` mm in view; each is suspect in `share` of its
/// frames, in runs of `run_length` frames on average (1: independent).
fn long_strip(mode: Mode, kind: Layout, share: f32, run_length: f32, width: f32, speed: f32, seed: u64) -> Run {
    let n = ((240.0 * speed + width) / if kind == Layout::Pairs { 16.0 } else { 33.0 }) as usize + 6;
    let w = layout(n, seed, kind);
    let mut l = rng(seed + 1000);
    let mut suspect: Vec<bool> = (0..n).map(|_| l.next_f32() < share).collect();
    run(mode, 240, seed, |i| Vec3::X * speed * i as f32, |i| {
        for s in suspect.iter_mut() {
            if l.next_f32() < 1.0 / run_length {
                *s = l.next_f32() < share;
            }
        }
        let x = speed * i as f32 + 100.0;
        w.iter().zip(&suspect).filter(|(p, _)| (p.x - x).abs() <= 0.5 * width).map(|(p, s)| sticker(*p, *s)).collect()
    })
}

/// Second review, 1: a relocation does not rest on suspect dots alone. (Before: 9 of these 24 runs
/// jumped, by up to 1290 mm.) What is left is the drift of a map extended over 1.2 m.
#[test]
fn a_relocation_needs_trusted_dots() {
    let mut fixed = 0;
    for seed in 0..24 {
        let r = long_strip(Mode::Suspect, Layout::Pairs, 0.75, 1.0, 200.0, 5.0, seed);
        assert!(r.worst() < 5.0, "seed {seed}: {} mm", r.worst());
        fixed += r.fixed();
    }
    assert!(fixed >= 1700, "{fixed} of 5760");
}

/// The same for a pose found after a gap: line pieces that got into the first map say that the
/// scanner is where it was before. (Before: fixed from the first such frame on, 90 mm off.)
#[test]
fn a_pose_after_a_gap_needs_trusted_dots() {
    let (w, p) = (stickers(4), pieces(4, true));
    for trusted in [2, 0] {
        let r = run(Mode::Suspect, 40, 4, |i| Vec3::X * 3.0 * i as f32, |i| match i {
            0 => w.iter().map(|q| sticker(*q, false)).chain(p.iter().map(|q| piece(*q, false))).collect(),
            1..=2 => w.iter().map(|q| sticker(*q, false)).collect(),
            3..=29 => Vec::new(),
            _ => p.iter().enumerate().map(|(k, q)| piece(*q, k >= trusted)).collect(),
        });
        assert!(r.error[30..].iter().all(|e| e.is_none()), "{trusted} trusted: {:?}", &r.error[30..]);
        assert!(r.error[..3].iter().all(|e| e.is_some_and(|e| e < 0.5)));
    }
}

/// The same rule where all stickers match and only their flags differ: a strong relocation, a pose
/// within gates that a few frames without a pose have widened, and the first pose on a stored map.
#[test]
fn a_pose_away_from_the_last_needs_three_trusted_dots() {
    let w = stickers(8);
    for (jump, gap) in [(120.0, 2u64), (25.0, 4)] {
        for (trusted, fixed) in [(0, false), (2, false), (3, true)] {
            let back = 10 + gap;
            let r = run(Mode::Suspect, back + 5, 6, |i| Vec3::X * if i < 10 { 0.0 } else { jump }, |i| match i {
                0..10 => w.iter().map(|p| sticker(*p, false)).collect(),
                _ if i < back => Vec::new(),
                _ => w.iter().enumerate().map(|(k, p)| sticker(*p, k >= trusted)).collect(),
            });
            assert!(r.error[back as usize..].iter().all(|e| e.is_some() == fixed), "{jump} mm away after {gap} frames, {trusted} trusted: {:?}", r.error);
            assert!(r.worst() < 0.5);
        }
    }
    for (trusted, fixed) in [(0, false), (2, false), (3, true)] {
        let mut map = MarkerMap::new();
        for p in &w {
            map.add(*p, 3.0);
        }
        let mut t = MarkerTracker::with_fixed_map(config(), map);
        for i in 0..5 {
            let (f, d) = hand_detection(&w, &Transform::default(), i, &(0..8).map(|k| k >= trusted).collect::<Vec<_>>());
            let hint = t.estimate_detected(&f, d, &Transform::default());
            assert_eq!(hint.map(|h| h.kind) == Some(HintKind::Fixed), fixed, "stored map, {trusted} trusted, frame {i}: {hint:?} {:?}", t.report());
        }
    }
}

/// Second review, 2: the first map shrinks to two stickers in view before the scanner has moved
/// 1 mm, or after it stood still for 30 frames. The other stickers check out against the two at
/// once, also with five line pieces among them. (Before: 1 of 60 and 31 of 60 frames, for good.)
#[test]
fn h1_stickers_hidden_before_the_scanner_moved_do_not_lose_the_pass() {
    for (first, hidden) in [(4, 2), (6, 4), (4, 1)] {
        for (still, frames) in [(0u64, 30u64), (1, 30), (30, 60)] {
            for (speed, share, n_pieces) in [(2.0f32, 1.0f32, 0), (2.0, 0.35, 0), (0.3, 1.0, 0), (2.0, 1.0, 5), (0.3, 0.35, 5)] {
                let mut fixed = 0;
                for seed in 0..10 {
                    let (w, p) = (layout(first + 4, seed, Layout::Random), pieces(n_pieces, seed % 2 == 0));
                    let mut l = rng(seed + 1000);
                    let r = run(Mode::Suspect, frames, seed, |i| Vec3::X * speed * i.saturating_sub(still) as f32, |i| {
                        let seen = (0..first + 4).filter(|&k| k >= hidden || i < still.max(1));
                        seen.map(|k| sticker(w[k], k >= first && (i == 0 || l.next_f32() < share))).chain(p.iter().map(|p| piece(*p, true))).collect()
                    });
                    assert!(r.worst() < 2.0, "{hidden} of {first} hidden, still {still}, {speed} mm/frame, {n_pieces} pieces, seed {seed}: {} mm", r.worst());
                    fixed += r.fixed() as u64;
                }
                let least = if n_pieces == 0 { 10 * frames } else { 9 * frames };
                assert!(fixed >= least, "{hidden} of {first} hidden, still {still}, {speed} mm/frame, share {share}, {n_pieces} pieces: {fixed} of {}", 10 * frames);
            }
        }
    }
}

/// Two map markers and the helpers that agree with them, not proven yet: pieces beside them are
/// left out, and two groups that both agree give no pose.
#[test]
fn two_map_markers_pick_the_helpers_that_agree() {
    let w = layout(6, 3, Layout::Random);
    let (cfg, moved) = (config(), Vec3::new(1.5, 0.0, 1.0));
    let fit_with = |suspect: usize, helpers: &[Vec3], seen: &[Vec3]| {
        let list: Vec<Helper> = helpers.iter().map(|p| Helper::new(*p, *p, 1)).collect();
        let dots: Vec<Vec3> = w[..2].iter().chain(seen).map(|p| *p - moved).collect();
        let flags: Vec<bool> = (0..dots.len()).map(|k| k < suspect || k >= 2).collect();
        checked_fit(&dots, &flags, &w[..2], &[true; 2], &list, &cfg, &Transform::default()).map(|(m, h)| {
            assert!(m.transform.translation.distance(moved) < 0.01, "{:?}", m.transform);
            (m.inliers(), h)
        })
    };
    let fit = |helpers: &[Vec3], seen: &[Vec3]| fit_with(0, helpers, seen);
    // Four real ones and five pieces: the pieces did not move in the sensor frame.
    let p = pieces(5, true);
    let seen: Vec<Vec3> = w[2..].iter().copied().chain(p.iter().map(|p| *p + moved)).collect();
    assert_eq!(fit(&[&w[2..], &p[..]].concat(), &seen), Some((2, (0..4).map(|k| (k + 2, k)).collect())));
    assert_eq!(fit(&p, &p.iter().map(|p| *p + moved).collect::<Vec<_>>()), None, "pieces alone contradict the two");
    assert_eq!(fit(&w[2..4], &w[2..4]), None, "two helpers are too few");
    assert_eq!(fit(&[&w[2..4], &p[..1]].concat(), &[w[2], w[3], p[0] + moved]), None, "two of three agree");
    assert_eq!(fit_with(1, &w[2..], &w[2..]), None, "one of the two is suspect in this frame");
    // A second group, turned by a few degrees about the line through the two: agrees with them too.
    let axis = (w[1] - w[0]).normalize();
    let turn = glam::Quat::from_axis_angle(axis, 0.03);
    let turned: Vec<Vec3> = p[..4].iter().map(|q| w[0] + turn * (*q - w[0])).collect();
    assert_eq!(fit(&[&w[2..], &p[..4]].concat(), &[&w[2..], &turned[..]].concat()), None, "ambiguous");
}

/// Second review, 3: mapped stickers that are suspect for a while keep the pose, although they were
/// seen trusted in one frame only, or ten; one trusted sticker per frame is enough. (Before: 6
/// stickers 59, 8 stickers 35 and 12 stickers 25 of 61 frames after one trusted frame.)
#[test]
fn a_stretch_of_suspect_sightings_keeps_the_pose() {
    for n in [6, 8, 12] {
        for before in [1u64, 10] {
            for speed in [0.5, 3.0] {
                for seed in 0..10 {
                    let w = layout(n, seed, Layout::Random);
                    let mut l = rng(seed + 9);
                    let r = run(Mode::Suspect, before + 60, seed, |i| Vec3::X * speed * i as f32, |i| {
                        let trusted = (l.next_f32() * n as f32) as usize;
                        (0..n).map(|k| sticker(w[k], i >= before && k != trusted)).collect()
                    });
                    assert_eq!(r.fixed() as u64, before + 60, "{n} stickers, {before} trusted frames, {speed} mm/frame, seed {seed}");
                    assert!(r.worst() < 0.5, "{} mm", r.worst());
                }
            }
        }
        // None trusted at all, after ten frames in which they kept their place over 50 mm.
        for seed in 0..10 {
            let w = layout(n, seed, Layout::Random);
            let r = run(Mode::Suspect, 70, seed, |i| Vec3::X * 5.0 * i as f32, |i| w.iter().map(|p| sticker(*p, i >= 10)).collect());
            assert!(r.fixed() == 70 && r.worst() < 0.5, "{n} stickers, none trusted, seed {seed}: {} of 70", r.fixed());
        }
    }
}

/// What the fixes for 2 and 3 must not let in: line pieces that were trusted in the first frame, by
/// chance, carry no pose when they slide and no sticker is in view. Two of them do not pick the
/// other pieces as helpers; four with one of them trusted are not one marker more than a fixed
/// pose needs.
#[test]
fn pieces_of_the_first_map_do_not_pick_or_carry_pieces() {
    let (w, p) = (stickers(5), pieces(6, true));
    for speed in [0.8f32, 1.5, 3.0] {
        for first in 0..5 {
            // The stickers are gone from frame 1 on, before any helper is proven.
            let in_map = |k: usize| k == first || k == first + 1;
            let r = run(Mode::Suspect, 12, first as u64, |i| Vec3::Z * speed * i as f32, |i| {
                w.iter().filter(|_| i == 0).map(|q| sticker(*q, false)).chain(p.iter().enumerate().map(|(k, q)| piece(*q, i > 0 || !in_map(k)))).collect()
            });
            assert!(r.worst() < 0.5, "two pieces, {speed} mm/frame, pieces {first}..: {} mm {:?}", r.worst(), r.error);
        }
        for first in 0..3 {
            // The scanner moves along their plane for ten frames, then across it.
            let slide = |i: u64| Vec3::Z * speed * i.saturating_sub(10) as f32;
            let r = run(Mode::Suspect, 40, first as u64, |i| Vec3::X * speed.max(1.0) * i.min(10) as f32 + slide(i), |i| {
                let trusted = |k: usize| k == first || (i == 0 && (first..first + 4).contains(&k));
                w.iter().filter(|_| i <= 10).map(|q| sticker(*q, false)).chain(p.iter().enumerate().map(|(k, q)| sticker(*q + slide(i), !trusted(k)))).collect()
            });
            assert!(r.worst() < 2.0, "four pieces, {speed} mm/frame, pieces {first}..: {} mm {:?}", r.worst(), r.error);
        }
    }
}

/// Second review, 4: other layouts, and flags that come in runs of ten frames. Fewer frames are
/// kept than with independent flags; no pose jumps.
#[test]
fn m5_other_layouts_and_flags_in_runs() {
    for (kind, share, run_length, width, speed, least) in [
        (Layout::Random, 0.5, 1.0, 200.0, 3.0, 2100),
        (Layout::Random, 0.5, 10.0, 200.0, 3.0, 1500),
        (Layout::Random, 0.75, 10.0, 300.0, 5.0, 1200),
        (Layout::Pairs, 0.5, 10.0, 200.0, 3.0, 1800),
        (Layout::Pairs, 0.75, 10.0, 200.0, 3.0, 400),
    ] {
        let mut fixed = 0;
        for seed in 0..10 {
            let r = long_strip(Mode::Suspect, kind, share, run_length, width, speed, seed);
            assert!(r.worst() < 5.0, "{kind:?}, share {share}, runs of {run_length}, seed {seed}: {} mm", r.worst());
            fixed += r.fixed();
        }
        eprintln!("{kind:?}, share {share}, runs of {run_length}, {width} mm in view, {speed} mm/frame: {fixed} of 2400");
        assert!(fixed >= least, "{kind:?}, share {share}, runs of {run_length}: {fixed} of 2400");
    }
}

/// Aim 1 with line pieces among the suspects: the pose of a frame never follows them, not when
/// they are the majority, not when trusted stickers leave the view, not when they are trusted now
/// and then. Rules off follow them (the control). Commit 54c6161 (pieces as provisional map
/// markers) placed up to 510 of 1440 frames wrongly in the second scenario.
#[test]
fn sliding_pieces_never_carry_a_pose() {
    let mut off_wrong = 0;
    for two_edges in [false, true] {
        let p = pieces(5, two_edges);
        for seed in 0..6 {
            for speed in [1.2, 3.0] {
                let r = strip(Mode::Suspect, 0.5, speed, seed, &p, 0.08);
                assert!(r.worst() < 2.0, "strip, two edges {two_edges}, {speed} mm/frame, seed {seed}: {} mm", r.worst());
                off_wrong += usize::from(strip(Mode::Off, 0.5, speed, seed, &p, 0.08).worst() > 2.0);
            }
        }
        for (n, hidden) in [(4, 1), (4, 2), (5, 1), (5, 2), (5, 3)] {
            let w = stickers(n);
            for seed in 0..12 {
                let mut d = rng(seed + 77);
                let a = d.next_f32() * std::f32::consts::TAU;
                let dir = Vec3::new(a.cos(), 0.4 * (d.next_f32() - 0.5), a.sin()).normalize();
                for speed in [0.4, 1.2, 2.5] {
                    let r = run(Mode::Suspect, 48, seed, |i| dir * speed * i as f32, |i| {
                        (0..n).filter(|&k| k >= hidden || !(2..6).contains(&(i % 8))).map(|k| sticker(w[k], false)).chain(p.iter().map(|p| piece(*p, true))).collect()
                    });
                    assert!(r.worst() < 1.0, "{hidden} of {n} hidden, two edges {two_edges}, {speed} mm/frame, seed {seed}: {} mm", r.worst());
                    assert_eq!(r.tracker.map().lock().unwrap().len(), n);
                }
            }
        }
    }
    assert!(off_wrong > 0, "control: with the rules off the pieces do carry poses");
}

/// Pieces that kept their place for ten frames (the scanner moved along their laser plane) are
/// proven helpers; when the scanner turns across it with few stickers in view, they still do not
/// carry a wrong pose.
#[test]
fn proven_helpers_that_start_to_slide_carry_no_wrong_pose() {
    let mut proven = 0;
    for two_edges in [false, true] {
        let p = pieces(6, two_edges);
        for in_view in 0..4 {
            for speed in [0.3f32, 0.8, 1.5, 3.0] {
                for (k, across) in [Vec3::Z, Vec3::Y, Vec3::new(0.0, 0.7, 0.714), Vec3::new(0.5, 0.0, 0.866)].into_iter().enumerate() {
                    let w = stickers(5);
                    let along = (Vec3::X - across * across.x) * speed.max(1.0);
                    let slide = |i: u64| across * speed * i.saturating_sub(10) as f32;
                    let r = run(Mode::Suspect, 40, k as u64, |i| along * i.min(10) as f32 + slide(i), |i| {
                        (0..5).filter(|&j| i <= 10 || j < in_view).map(|j| sticker(w[j], false)).chain(p.iter().map(|p| sticker(*p + slide(i), true))).collect()
                    });
                    proven += usize::from(r.helpers[11..].iter().any(|h| *h > 0));
                    assert!(r.worst() < 2.0, "{in_view} stickers, {speed} mm/frame, across {across}, two edges {two_edges}: {} mm {:?}", r.worst(), r.error);
                }
            }
        }
    }
    assert!(proven > 0, "the scenario reaches the helpers");
}

/// Three line pieces are trusted by chance in the frame that makes the first map, suspect ever
/// after. Suspect more often than trusted, they have no say in the poses helpers support.
#[test]
fn pieces_in_the_first_map_have_no_say() {
    let (w, p) = (stickers(5), pieces(6, true));
    for in_view in 0..4 {
        for speed in [0.3f32, 0.8, 1.5, 3.0] {
            for first in 0..4 {
                let slide = |i: u64| Vec3::Z * speed * i.saturating_sub(10) as f32;
                let r = run(Mode::Suspect, 40, first as u64, |i| Vec3::X * speed.max(1.0) * i.min(10) as f32 + slide(i), |i| {
                    (0..5)
                        .filter(|&j| i <= 10 || j < in_view)
                        .map(|j| sticker(w[j], false))
                        .chain(p.iter().enumerate().map(|(k, p)| sticker(*p + slide(i), i > 0 || !(first..first + 3).contains(&k))))
                        .collect()
                });
                assert_eq!(r.tracker.founded_markers().len(), 8, "the scenario: three pieces in the map");
                assert!(r.worst() < 2.0, "{in_view} stickers, {speed} mm/frame, pieces {first}..: {} mm {:?}", r.worst(), r.error);
            }
        }
    }
}

/// The rules off are unchanged by all this, also when the first map comes from the frame before
/// (a dense mode: the slam pose follows the geometry). Commit 54c6161 put it one frame off (4 mm).
#[test]
fn a_late_first_map_without_suspects_is_placed_at_its_own_frame() {
    let w = stickers(8);
    let mut t = MarkerTracker::new(config());
    let at = |i: u64| Transform::from_rotation_translation(glam::Quat::IDENTITY, Vec3::X * 4.0 * i as f32);
    for i in 0..6u64 {
        let seen = &w[..if i == 0 { 3 } else { 8 }];
        let (f, d) = hand_detection(seen, &at(i), i, &vec![false; seen.len()]);
        if let Some(h) = t.estimate_detected(&f, d, &at(i.saturating_sub(1))) {
            assert!(h.pose.translation.distance(at(i).translation) < 0.01, "frame {i}: {h:?}");
        }
    }
    assert_eq!(t.map().lock().unwrap().len(), 8);
}

/// Review L1: a line piece that passes a new sticker does not use up its sightings. (Commit
/// beb811c: the sticker joined up to 3 frames later.)
#[test]
fn l1_a_piece_next_to_a_new_sticker_does_not_delay_it() {
    let (w, new) = (stickers(6), Vec3::new(75.0, 300.0, 5.0));
    let joined = |beside: Option<Vec3>| {
        let r = run(Mode::Suspect, 20, 3, |i| Vec3::X * 1.2 * i as f32, |i| {
            // The piece comes first in the list, as a detection further left does.
            let passing = beside.filter(|_| i >= 1).map(|d| piece(new + d, true));
            w.iter().map(|p| sticker(*p, false)).chain(passing).chain((i >= 1).then_some(sticker(new, false))).collect()
        });
        r.tracker.founded_markers().iter().find(|f| f.position.distance(new) < 1.0).expect("the sticker joined").frame
    };
    let alone = joined(None);
    let beside: Vec<u64> = (-8..=2).map(|d| joined(Some(Vec3::new(d as f32, 0.5, 0.0)))).collect();
    assert!(alone == 6 && beside.iter().all(|f| *f == alone), "alone {alone}, with a piece passing {beside:?}");
}

/// Review L2: a suspect dot in the capture cylinder does not make the first map of a turntable
/// pass take the cylinder's three trusted markers and leave out the three on the rim.
#[test]
fn l2_the_turntable_first_map_counts_trusted_markers() {
    let inside = ring(7, 3, 300.0, 5.0, 35.0, &[]);
    let rim = ring(8, 3, 300.0, 60.0, 90.0, &inside);
    let dot = ring(21, 1, 300.0, 5.0, 35.0, &inside);
    let region = CarrierRegion { normal: -Vec3::Y, offset: -300.0, center: Vec3::new(AXIS.x, 300.0, 0.0), radius_mm: 40.0, height_mm: 80.0, plane_tol_mm: 3.0 };
    let mut t = MarkerTracker::new(config());
    t.enable_turntable_split();
    t.set_turntable_region(Some(region));
    let world = [inside, rim, dot].concat();
    let (f, d) = hand_detection(&world, &Transform::default(), 0, &[false, false, false, false, false, false, true]);
    let hint = t.estimate_detected(&f, d, &Transform::default());
    assert_eq!(hint.map(|h| h.kind), Some(HintKind::Fixed));
    assert_eq!(t.map().lock().unwrap().positions(), world[..6].to_vec());
}

/// Review L3: suspect dots that match nothing do not weaken a relocation.
#[test]
fn l3_unmatched_suspects_do_not_delay_a_relocation() {
    let w = stickers(8);
    let first = |suspects: usize| {
        let p: Vec<Vec3> = (0..suspects).map(|k| Vec3::new(140.0 + 21.0 * k as f32, 284.0, if k % 3 == 0 { 20.0 } else { -20.0 + 7.0 * k as f32 })).collect();
        // Ten frames, five without a marker, then 120 mm away.
        let r = run(Mode::Suspect, 25, 2, |i| if i < 10 { Vec3::X * i as f32 } else { Vec3::new(120.0, 0.0, 20.0) }, |i| match i {
            0..10 => w.iter().map(|p| sticker(*p, false)).collect(),
            10..15 => Vec::new(),
            _ => w[1..].iter().map(|p| sticker(*p, false)).chain(p.iter().map(|p| piece(*p, true))).collect(),
        });
        assert!(r.worst() < 0.5);
        r.error.iter().skip(15).position(|e| e.is_some())
    };
    assert_eq!((first(0), first(8)), (Some(0), Some(0)));
}

/// Review L5: the first map from a frame whose pose came later (`pending`) takes the trusted
/// markers only, at that frame's pose; the suspects become helpers.
#[test]
fn l5_a_pending_first_map_takes_trusted_markers_only() {
    let w = stickers(8);
    let mut t = MarkerTracker::new(config());
    let at = |i: u64| Transform::from_rotation_translation(glam::Quat::IDENTITY, Vec3::X * 4.0 * i as f32);
    let flags = [false, true, false, false, true, false, false, true];
    for i in 0..4u64 {
        let seen = &w[..if i == 0 { 3 } else { 8 }];
        let (f, d) = hand_detection(seen, &at(i), i, if i == 0 { &[false; 3] } else { &flags });
        let hint = t.estimate_detected(&f, d, &at(i.saturating_sub(1)));
        if i >= 2 {
            assert!(hint.is_some_and(|h| h.kind == HintKind::Fixed && h.pose.translation.distance(at(i).translation) < 0.01), "frame {i}: {hint:?}");
            let map = t.map().lock().unwrap().positions();
            assert_eq!(map.len(), 5);
            for (k, p) in w.iter().enumerate() {
                assert_eq!(map.iter().any(|q| q.distance(*p) < 0.01), !flags[k], "sticker {k}, frame {i}");
            }
        }
    }
}

/// Review L5: the markers' dots in the view follow the markers: tracking are the trusted ones of
/// the first map, later also the suspects that match or help, never a line piece.
#[test]
fn l5_the_view_shows_which_dots_track() {
    let (w, p) = (stickers(8), pieces(4, false));
    let mut t = MarkerTracker::new(config());
    let mut last = Transform::default();
    for i in 0..12u64 {
        let x = Vec3::X * 2.0 * i as f32;
        let truth = Transform::from_rotation_translation(glam::Quat::IDENTITY, x);
        // Pieces and suspects between the trusted ones, one dot of no marker first. From frame 6
        // on two of the four trusted stickers are hidden.
        let trusted = |k: usize| matches!(k, 0 | 3 | 4 | 7);
        let hidden = |k: usize| i >= 6 && matches!(k, 0 | 3);
        let mut seen: Vec<(Vec3, bool, bool)> = Vec::new();
        for k in 0..8 {
            if k % 2 == 0 {
                seen.push((p[k / 2] + x, true, false));
            }
            if !hidden(k) {
                seen.push((w[k], !trusted(k), trusted(k) || i >= 6));
            }
        }
        let flags: Vec<bool> = seen.iter().map(|s| s.1).collect();
        let world: Vec<Vec3> = seen.iter().map(|s| s.0).collect();
        let (f, mut d) = hand_detection(&world, &truth, i, &flags);
        d.dots = vec![DotState { x: 0.0, y: 0.0, radius: 3.0, triangulated: true, tracking: false, fixed: false }; world.len() + 1];
        d.marker_dots = (1..=world.len()).map(Some).collect();
        let hint = t.estimate_detected(&f, d, &last).expect("a pose");
        assert_eq!(hint.kind, HintKind::Fixed, "frame {i}");
        last = hint.pose;
        let tracking: Vec<bool> = t.frame_state().dots.iter().map(|d| d.tracking).collect();
        let want: Vec<bool> = std::iter::once(false).chain(seen.iter().map(|s| s.2)).collect();
        assert_eq!(tracking, want, "frame {i}, helpers {}", t.report().helpers);
    }
}

/// Review L5: a pass continued on a seeded map. Suspect dots match the seeded markers (they carry
/// the pose) but neither move them nor join.
#[test]
fn l5_a_seeded_map_takes_no_suspect_marker() {
    let (w, extra) = (stickers(8), Vec3::new(75.0, 300.0, 5.0));
    let mut seed = MarkerMap::new();
    for p in &w {
        seed.add(*p, 3.0);
    }
    let mut t = MarkerTracker::new(config());
    t.seed_map(seed);
    let mut last = Transform::default();
    let mut fixed = 0;
    for i in 0..30u64 {
        let truth = Transform::from_rotation_translation(glam::Quat::IDENTITY, Vec3::new(30.0 + i as f32, 0.0, 0.0));
        // Six of the nine suspect, 0.5 mm off their places.
        let world: Vec<Vec3> = w.iter().enumerate().map(|(k, p)| *p + if k >= 3 { Vec3::Z * 0.5 } else { Vec3::ZERO }).chain([extra]).collect();
        let (f, d) = hand_detection(&world, &truth, i, &[false, false, false, true, true, true, true, true, true]);
        if let Some(h) = t.estimate_detected(&f, d, &last).filter(|h| h.kind == HintKind::Fixed) {
            assert!(h.pose.translation.distance(truth.translation) < 1.0, "frame {i}: {:?}", h.pose.translation);
            last = h.pose;
            fixed += 1;
        }
    }
    assert!(fixed >= 28, "{fixed} of 30");
    let map = t.map().lock().unwrap().clone();
    assert_eq!(map.len(), 8, "the suspect dot did not join");
    for (m, p) in map.markers.iter().zip(&w).skip(3) {
        assert!(m.pos().distance(*p) < 1e-3 && m.observations == SEED_OBSERVATIONS, "{m:?} moved from {p:?}");
    }
}

/// Review L5: a captured marker map (recording, then refinement) holds the trusted markers only.
#[test]
fn l5_a_captured_marker_map_holds_trusted_markers_only() {
    let (w, p) = (stickers(9), pieces(5, true));
    let r = run(Mode::Suspect, 60, 9, |i| Vec3::new(1.5 * i as f32, 0.0, 0.5 * i as f32), |i| {
        (0..9).map(|k| sticker(w[k], k == 8 || (k >= 5 && i % 2 == 0))).chain(p.iter().map(|p| piece(*p, true))).collect()
    });
    assert!(r.fixed() == 60 && r.worst() < 0.5);
    let (stored, report) = crate::StoredMarkerMap::captured("suspects", &r.tracker.map(), &r.tracker.observations());
    assert_eq!((stored.map.len(), report.pruned), (8, 0));
    for p in &w[..8] {
        assert!(stored.map.markers.iter().any(|m| m.pos().distance(*p) < 0.2), "{p:?}");
    }
}

/// What helpers may do for a pose: complete one that two map markers with a say check, never one
/// with a single such marker, and before they are proven only beside three.
#[test]
fn helpers_never_carry_a_pose_alone() {
    let w = stickers(8);
    let cfg = config();
    let fit = |say: usize, no_say: usize, helpers: usize, proven: bool| {
        let n = say + no_say;
        let trusted: Vec<bool> = (0..n).map(|k| k < say).collect();
        let list: Vec<Helper> = w[n..n + helpers].iter().map(|p| Helper { proven, ..Helper::new(*p, *p, 1) }).collect();
        assisted_fit(&w[..n + helpers], &w[..n], &trusted, &list, &cfg, &Transform::default(), !proven).map(|(m, h)| (m.inliers(), h.len()))
    };
    assert_eq!(fit(2, 0, 4, true), Some((2, 4)));
    assert_eq!(fit(1, 0, 6, true), None);
    assert_eq!(fit(1, 2, 4, true), None, "map markers without a say do not check it either");
    assert_eq!(fit(2, 0, 2, true), None, "two helpers beside two are too few to be contradicted");
    assert_eq!(fit(3, 0, 1, false), Some((3, 1)));
    assert_eq!(fit(2, 0, 5, false), None, "unproven");
}

/// Helpers are forgotten when they were not seen for `new_marker_gap_frames` frames, so nothing
/// stale is matched after a long loss (one such frame was 63 mm off before this rule).
#[test]
fn helpers_expire() {
    let w = stickers(8);
    let mut t = MarkerTracker::new(config());
    let gap = t.config.new_marker_gap_frames;
    for i in 0..gap + 3 {
        let seen = &w[..if i == 0 { 8 } else { 2 }];
        let (f, d) = hand_detection(seen, &Transform::default(), i, &(0..seen.len()).map(|k| i == 0 && k >= 4).collect::<Vec<_>>());
        t.estimate_detected(&f, d, &Transform::default());
        assert_eq!(t.helpers.len(), if i <= gap { 4 } else { 0 }, "frame {i}");
    }
}

/// A first map of few trusted markers that went out of view before it gave one fixed pose starts
/// again; its ids are not used twice.
#[test]
fn an_unused_first_map_starts_again() {
    let (w, others) = (stickers(8), stickers(20)[10..18].to_vec());
    let mut t = MarkerTracker::new(config());
    let mut last_fixed = false;
    for i in 0..30u64 {
        let (seen, flags): (&[Vec3], Vec<bool>) = match i {
            0 => (&w[..3], vec![false; 3]),
            1 => (&w, (0..8).map(|k| k >= 4).collect()),
            _ => (&others, (0..8).map(|k| k >= 4).collect()),
        };
        let (f, d) = hand_detection(seen, &Transform::default(), i, &flags);
        last_fixed = t.estimate_detected(&f, d, &Transform::default()).is_some_and(|h| h.kind == HintKind::Fixed);
    }
    assert!(last_fixed, "{:?}", t.report());
    let map = t.map().lock().unwrap().clone();
    assert!(map.markers.iter().all(|m| others.iter().any(|p| p.distance(m.pos()) < 1.0)), "the first markers are gone");
    assert!(map.markers.iter().all(|m| m.id >= 4), "new ids: {:?}", map.markers.iter().map(|m| m.id).collect::<Vec<_>>());
}

/// Six trusted base markers, well apart, at a fixed depth: the first map and the pose fit.
fn hand_base() -> Vec<Vec3> {
    (0..6).map(|k| Vec3::new(60.0 * k as f32, 300.0, if k % 2 == 0 { 40.0 } else { -40.0 })).collect()
}

#[test]
fn the_first_map_takes_trusted_markers_and_keeps_suspects_as_helpers() {
    let base = hand_base();
    let mut tracker = MarkerTracker::new(MarkerTrackerConfig { right_cx_offset: Some(OFFSET), ..Default::default() });
    let (f, d) = hand_detection(&base, &Transform::default(), 0, &[false, true, false, true, false, false]);
    let hint = tracker.estimate_detected(&f, d, &Transform::default());
    assert_eq!(hint.map(|h| h.kind), Some(HintKind::Fixed), "{:?}", tracker.report());
    assert_eq!((tracker.report().inliers, tracker.report().helpers), (4, 0));
    assert_eq!(tracker.map().lock().unwrap().positions(), [0, 2, 4, 5].map(|k| base[k]).to_vec(), "the trusted ones only");
    assert_eq!(tracker.founded_markers().iter().map(|f| (f.trusted_sightings, f.suspect_sightings)).collect::<Vec<_>>(), vec![(1, 0); 4]);
    assert_eq!(tracker.helpers.iter().map(|h| (h.position, h.proven)).collect::<Vec<_>>(), [1, 3].map(|k| (base[k], false)).to_vec());
}


#[test]
fn a_suspect_sighting_neither_founds_nor_confirms_a_new_map_marker() {
    let cfg = MarkerTrackerConfig { right_cx_offset: Some(OFFSET), record_observations: true, ..Default::default() };
    let base = hand_base();
    let half = Vec3::new(150.0, 300.0, 130.0);
    let always = Vec3::new(260.0, 300.0, 130.0);
    let gap = Vec3::new(-100.0, 300.0, 130.0);
    let frames = 21u64;

    // One run over the sequence. `suspect_mode` false gives every sighting the rules off
    // (nothing flagged); true flags them as described. The gap candidate's suspect sightings
    // sit 4 mm off its true place (a wrong pairing), to show they are not averaged in.
    let run = |suspect_mode: bool| {
        let mut tracker = MarkerTracker::new(cfg.clone());
        let mut last = Transform::default();
        let mut kinds = Vec::new();
        for i in 0..frames {
            let truth = pose(0.0, 0.0, 0.0, Vec3::new(2.0 * i as f32, 0.0, 0.0));
            let mut world = base.clone();
            let mut flags = vec![false; base.len()];
            if i >= 1 {
                world.push(half);
                flags.push(suspect_mode && i % 2 == 1);
                world.push(always);
                flags.push(suspect_mode);
                world.push(gap);
                flags.push(suspect_mode && !(i == 1 || i >= 13));
            }
            // The gap candidate's suspect sightings are 4 mm off (wrong pairings).
            let mut positions: Vec<Vec3> = world.clone();
            if suspect_mode && i >= 2 && i <= 12 {
                *positions.last_mut().unwrap() += Vec3::new(4.0, 0.0, 0.0);
            }
            let (f, d) = hand_detection(&positions, &truth, i, &flags);
            let hint = tracker.estimate_detected(&f, d, &last);
            kinds.push(hint.map(|h| h.kind));
            if let Some(h) = hint.filter(|h| h.kind == HintKind::Fixed) {
                last = h.pose;
            }
        }
        (tracker, kinds)
    };

    let (suspect_tracker, suspect_kinds) = run(true);
    let (off_tracker, off_kinds) = run(false);
    assert!(suspect_kinds.iter().all(|k| *k == Some(HintKind::Fixed)), "suspect mode tracks every frame: {suspect_kinds:?}");
    assert!(off_kinds.iter().all(|k| *k == Some(HintKind::Fixed)), "rules off tracks every frame: {off_kinds:?}");

    let near = |tracker: &MarkerTracker, p: Vec3| tracker.founded_markers().iter().find(|f| f.position.distance(p) < 3.0).copied();
    let map_has = |tracker: &MarkerTracker, p: Vec3| tracker.map().lock().unwrap().markers.iter().any(|m| m.pos().distance(p) < 3.0);

    // Rules off: all three candidates join after `new_marker_sightings` sightings (frame 5,
    // the 6th frame seen).
    let need = cfg.new_marker_sightings;
    for (name, p) in [("half", half), ("always", always), ("gap", gap)] {
        let f = near(&off_tracker, p).unwrap_or_else(|| panic!("rules off: {name} joined the map"));
        assert_eq!(f.trusted_sightings, need, "rules off: {name} {f:?}");
        assert_eq!(f.suspect_sightings, 0);
        assert_eq!(f.frame, 1 + need as u64, "rules off: {name} joins on the {need}th sighting: {f:?}");
    }

    // Suspect mode (review 2026-12-22, M4): `half` (suspect on odd frames) still joins on
    // its trusted sightings, one every two frames -> twice as late; `always` (suspect every
    // frame) never joins; `gap` loses its newcomer during the 11-frame suspect stretch (the
    // suspect sightings no longer keep it alive past the trusted gap) and rejoins on its
    // later trusted sightings, with none of the suspect sightings averaged in.
    let f_half = near(&suspect_tracker, half).expect("suspect in half of its frames still joins");
    assert_eq!(f_half.trusted_sightings, need);
    assert_eq!(f_half.suspect_sightings, 4, "the odd frames 3-9 landed on the newcomer (frame 1 had none yet): {f_half:?}");
    let off_half = near(&off_tracker, half).unwrap();
    assert_eq!(f_half.frame, off_half.frame + need as u64, "joins twice as late as with the rules off: {f_half:?} vs {off_half:?}");

    assert!(!map_has(&suspect_tracker, always), "suspect in every frame never founds a map marker");
    assert!(near(&suspect_tracker, always).is_none(), "no founded entry for it: {:?}", suspect_tracker.founded_markers());

    let f_gap = near(&suspect_tracker, gap).expect("the gap candidate joins on its trusted sightings");
    assert_eq!(f_gap.trusted_sightings, need);
    assert_eq!(f_gap.suspect_sightings, 0, "the rejoined newcomer saw trusted sightings only: {f_gap:?}");
    assert_eq!(f_gap.frame, 18, "newcomer from frame 1 expired in the stretch, re-created at 13, joins at 17: {f_gap:?}");
    assert!(f_gap.position.distance(gap) < 1.0, "suspect sightings are not averaged into the position: {:?} vs {gap:?}", f_gap.position);
    assert!(map_has(&suspect_tracker, gap));

    // Review 2026-12-22, M3: only trusted sightings are recorded (seen_in is trusted-only).
    // The gap candidate appears in its trusted frames (1, then 13 on) and never in the
    // suspect stretch 2..=12; the half candidate in its trusted frames and from its join
    // on, never in the odd pre-join frames.
    let obs = suspect_tracker.observations();
    let obs = obs.lock().unwrap();
    let gap_id = suspect_tracker.map().lock().unwrap().markers.iter().find(|m| m.pos().distance(gap) < 3.0).map(|m| m.id);
    let half_id = suspect_tracker.map().lock().unwrap().markers.iter().find(|m| m.pos().distance(half) < 3.0).map(|m| m.id);
    let frames_with = |id: u32| -> Vec<u64> {
        obs.iter().filter(|o| o.markers.iter().any(|(mid, ..)| *mid == id)).map(|o| o.frame_index).collect()
    };
    let gap_id = gap_id.unwrap_or_else(|| panic!("gap is in the map"));
    let half_id = half_id.unwrap_or_else(|| panic!("half is in the map"));
    let gap_frames = frames_with(gap_id);
    assert!(!gap_frames.iter().any(|fi| (1..=12).contains(fi)), "no pre-join frame records the gap candidate (its first newcomer expired in the stretch): {gap_frames:?}");
    assert_eq!(gap_frames, (13..=20).collect::<Vec<u64>>(), "the rejoined newcomer's trusted frames, the join and the matched frames: {gap_frames:?}");
    let half_frames = frames_with(half_id);
    assert!(!half_frames.iter().any(|fi| [1u64, 3, 5, 7, 9].contains(fi)), "no odd pre-join frame records the half candidate: {half_frames:?}");
    assert_eq!(half_frames.len(), 15, "trusted frames 2,4,6,8 and 10..=20: {half_frames:?}");
    eprintln!(
        "suspect mode: half joins frame {} (rules off {}), gap joins frame {} after its newcomer expired in the suspect stretch, always never joins",
        f_half.frame,
        off_half.frame,
        f_gap.frame
    );
}


/// The open-issues 3.6 scenario, rendered: 8 real stickers (two of them crossed by a laser
/// line in most frames), a comb of laser-line pieces that slides 1.4-2.8 mm per frame along
/// an edge into view, a new real sticker suspect in half of its frames and one suspect in
/// every frame. Rules off: the comb founds map entries (the defect). Suspect mode: no comb
/// entry, every real sticker tracked, the half-suspect one joins late, the always-suspect
/// one never joins.
#[test]
fn suspect_mode_tracks_real_stickers_while_a_sliding_line_comb_never_founds_the_map() {
    rendered_comb_scene(false);
}

/// Review H1, rendered: the same scene, but four of the eight stickers are crossed from frame 0 on
/// (the first map holds the other four) and two of those four are hidden from frame 2 on. Six
/// real stickers stay in view, so no frame may be lost. (Commit beb811c lost 26 of 28.)
#[test]
fn rendered_crossings_in_the_first_frame_and_two_hidden_stickers_lose_no_frame() {
    rendered_comb_scene(true);
}

fn rendered_comb_scene(h1: bool) {
    use crate::detect::tests::{draw_ellipse_max, draw_gaussian_line};
    use scancraft_core::{RawCamera, StereoRectification};

    // POP 4 blue calibration geometry at 1280x1024 (raw pair triggers the laser-mode rules).
    const W: u32 = 1280;
    const H: u32 = 1024;
    const FX: f64 = 1482.669;
    const CX_L: f64 = 340.440;
    const CX_R: f64 = 950.008;
    const CY: f64 = 485.670;
    const BASELINE: f32 = 118.63;
    let raw_cam = |cx: f64| RawCamera {
        fx: FX,
        fy: FX,
        cx,
        cy: CY,
        distortion: [0.0; 5],
        raw_to_rectified: [FX, 0.0, cx, 0.0, FX, CY, 0.0, 0.0, 1.0],
    };
    let rig = Arc::new(StereoRig {
        width: W,
        height: H,
        intrinsics: PinholeIntrinsics { fx: FX as f32, fy: FX as f32, cx: CX_L as f32, cy: CY as f32 },
        baseline_mm: BASELINE,
        disparity_offset_px: 0.0,
        calibration_set: "blue".into(),
        rectification: Some(StereoRectification { left: raw_cam(CX_L), right: raw_cam(CX_R), right_cx: CX_R }),
    });
    let geo = StereoGeometry::from_rig(&rig, (CX_R - CX_L) as f32);

    // 8 real stickers on marker blocks around the sprayed part; stickers 1 and 5 are crossed
    // by a laser line in most frames (not frame 0, so all 8 enter the first map in both
    // modes). Peaks 162-255 as on the owner's recordings.
    let mut real_stickers: [(Vec3, f32, f32); 8] = [
        (Vec3::new(5.0, 290.0, 58.0), 3.0, 250.0),
        (Vec3::new(65.0, 295.0, 62.0), 3.0, 165.0),
        (Vec3::new(125.0, 305.0, 50.0), 3.0, 190.0),
        (Vec3::new(10.0, 300.0, -52.0), 3.0, 240.0),
        (Vec3::new(72.0, 292.0, -56.0), 1.5, 210.0),
        (Vec3::new(130.0, 310.0, -44.0), 1.5, 165.0),
        (Vec3::new(145.0, 298.0, 6.0), 1.5, 235.0),
        (Vec3::new(40.0, 296.0, 20.0), 1.5, 175.0),
    ];
    if h1 {
        // As dim as 1 and 5, so that the rules distrust them when crossed.
        (real_stickers[2].2, real_stickers[7].2) = (165.0, 165.0);
    }
    // Two more real stickers that slide into view later: `half` crossed (suspect) on odd
    // frames only, `always` crossed on every frame. They sit on different image rows (z 80
    // vs 30): two markers on one row compete for the same right-image detections in the
    // stereo matching and both stop triangulating.
    let half = (Vec3::new(210.0, 292.0, 80.0), 3.0, 165.0);
    let always = (Vec3::new(225.0, 292.0, 30.0), 3.0, 165.0);

    // The comb: 5 laser-line pieces fixed on the part along an edge below the stickers,
    // staggered so no two share a stereo row and none is within the newcomer merge distance
    // of another. They slide into view from the right as the scanner moves +X.
    let comb: [(Vec3, f32); 5] = [
        (Vec3::new(190.0, 288.0, -70.0), 92.0),
        (Vec3::new(194.5, 288.0, -74.0), 96.0),
        (Vec3::new(199.0, 288.0, -78.0), 100.0),
        (Vec3::new(203.5, 288.0, -82.0), 104.0),
        (Vec3::new(208.0, 288.0, -86.0), 108.0),
    ];

    // Scanner motion: 1.4-2.8 mm per frame along +X (the comb slides that much per frame in
    // the sensor frame, over the newcomer's 1 mm shift limit).
    let speeds = [1.4f32, 1.75, 2.1, 2.45, 2.8];
    let xs: Vec<f32> = (0..28u64).scan(0.0f32, |x, i| {
        let x0 = *x;
        *x += speeds[(i as usize) % speeds.len()];
        Some(x0)
    }).collect();

    let mut frames = Vec::new();
    let mut truths = Vec::new();
    for (i, &x) in xs.iter().enumerate() {
        let i = i as u64;
        let truth = pose(0.0, 0.0, 0.0, Vec3::new(x, 0.0, 0.0));
        let inv = truth.inverse();
        let (mut l, mut r) = (blank(W, H, 16), blank(W, H, 16));
        let line_angle = if i % 2 == 0 { 1.18f32 } else { std::f32::consts::PI - 1.18 };
        // Background fan of parallel laser lines of the active Cross Lines family.
        for img in [&mut l, &mut r] {
            for k in 0..11 {
                draw_gaussian_line(img, 90.0 + k as f32 * 115.0 + (i as f32 * 3.0) % 40.0, 512.0, line_angle, 1.4, 88.0);
            }
        }
        // The comb pieces, each on its laser line.
        for &(p, peak) in &comb {
            let s = inv.transform_point3(p);
            let Some((pl, pr)) = geo.project(s) else { continue };
            let (ra, rb) = (1.6 * geo.fx / s.y, 1.2 * geo.fx / s.y);
            for (img, pt) in [(&mut l, pl), (&mut r, pr)] {
                draw_gaussian_line(img, pt.x, pt.y, line_angle, 1.4, 88.0);
                draw_ellipse_max(img, pt.x, pt.y, ra, rb, 0.2, peak);
            }
        }
        // Real stickers: clear a dark ring, draw the sticker, and the crossing line where
        // the frame has one (135 peak: a 165 sticker over it is not clearly brighter, has no
        // dark ring all round and is under 1.3x the line, so the rules distrust it).
        for (idx, &(p, rad_mm, peak)) in real_stickers.iter().chain([half, always].iter()).enumerate() {
            let s = inv.transform_point3(p);
            let Some((pl, pr)) = geo.project(s) else { continue };
            let rad = rad_mm * geo.fx / s.y;
            if h1 && i >= 2 && matches!(idx, 0 | 4) {
                continue;
            }
            let crossed = match idx {
                1 | 2 | 5 | 7 if h1 => i % 3 != 2,
                1 | 5 => i % 3 != 0,
                8 => i % 2 == 1,
                9 => true,
                _ => false,
            };
            for (img, pt) in [(&mut l, pl), (&mut r, pr)] {
                draw_ellipse(img, pt.x, pt.y, rad + 9.0, rad + 9.0, 0.0, 16.0);
                draw_ellipse(img, pt.x, pt.y, rad, rad, 0.0, peak);
                if crossed {
                    draw_gaussian_line(img, pt.x, pt.y, line_angle, 1.4, 135.0);
                }
            }
        }
        let mut f = SensorFrame::new(i, i * 33);
        f.ir = Some(IrImages { left: l, right: Some(r), rectified: false, rig: Some(rig.clone()) });
        frames.push(f);
        truths.push(truth);
    }

    let run = |cfg: MarkerTrackerConfig| {
        let mut tracker = MarkerTracker::new(cfg);
        let mut last = Transform::default();
        let mut kinds = Vec::new();
        let mut max_err = 0.0f32;
        for (f, truth) in frames.iter().zip(&truths) {
            let hint = tracker.estimate(f, &last);
            kinds.push(hint.map(|h| h.kind));
            if let Some(h) = hint.filter(|h| h.kind == HintKind::Fixed) {
                max_err = max_err.max(h.pose.translation.distance(truth.translation));
                last = h.pose;
            }
        }
        (tracker, kinds, max_err)
    };

    let off_cfg = MarkerTrackerConfig { record_observations: true, ..MarkerTrackerConfig::cross_lines_dark().without_line_pieces() };
    let suspect_cfg = MarkerTrackerConfig { record_observations: true, ..MarkerTrackerConfig::cross_lines_dark_suspect() };
    let (off_tracker, off_kinds, off_err) = run(off_cfg);
    let (sus_tracker, sus_kinds, sus_err) = run(suspect_cfg);
    assert!(off_kinds.iter().all(|k| *k == Some(HintKind::Fixed)), "rules off tracks every frame: {off_kinds:?}");
    assert!(sus_kinds.iter().all(|k| *k == Some(HintKind::Fixed)), "suspect mode tracks every frame: {sus_kinds:?}");

    if h1 {
        eprintln!("rendered H1: max pose error off {off_err:.3}, suspect {sus_err:.3} mm; founded {:?}", sus_tracker.founded_markers());
        assert_eq!(sus_tracker.founded_markers().iter().filter(|f| f.frame == 1).count(), 4, "four trusted stickers make the first map");
        assert!(sus_err < 1.0, "suspect mode pose error {sus_err:.3} mm");
        return;
    }

    let map_of = |t: &MarkerTracker| t.map().lock().unwrap().clone();
    let (off_map, sus_map) = (map_of(&off_tracker), map_of(&sus_tracker));
    let near_any = |map: &MarkerMap, points: &[Vec3], dist: f32| map.markers.iter().filter(|m| points.iter().any(|p| p.distance(m.pos()) < dist)).count();
    let comb_points: Vec<Vec3> = comb.iter().map(|(p, _)| *p).collect();
    let base_points: Vec<Vec3> = real_stickers.iter().map(|(p, _, _)| *p).collect();

    // The defect, with the rules off: comb pieces found map entries after their 5 sightings.
    let off_comb = near_any(&off_map, &comb_points, 2.0);
    assert!(off_comb >= 3, "rules off: the comb enters the map (the defect), got {off_comb} of 5: {:?}", off_map.markers.iter().map(|m| m.pos()).collect::<Vec<_>>());
    // Suspect mode: no comb entry at all, and every real sticker that is not suspect in
    // every frame is in the map.
    assert_eq!(near_any(&sus_map, &comb_points, 2.0), 0, "suspect mode: no comb entry: {:?}", sus_map.markers.iter().map(|m| m.pos()).collect::<Vec<_>>());
    assert_eq!(near_any(&sus_map, &base_points, 1.0), 8, "all 8 first-map stickers are in the map: {:?}", sus_map.markers.iter().map(|m| m.pos()).collect::<Vec<_>>());
    assert_eq!(near_any(&sus_map, &[half.0], 2.0), 1, "the half-suspect sticker joins: {:?}", sus_map.markers.iter().map(|m| m.pos()).collect::<Vec<_>>());
    assert_eq!(near_any(&sus_map, &[always.0], 2.0), 0, "the always-suspect sticker never joins");
    // Rules off, for comparison: the always-suspect sticker joins like any real one.
    assert_eq!(near_any(&off_map, &[always.0], 2.0), 1, "rules off: the always-crossed sticker joins");

    // Join frames and the delay of the half-suspect sticker (founded entries).
    let joined_near = |t: &MarkerTracker, p: Vec3| t.founded_markers().iter().find(|f| f.position.distance(p) < 2.0).copied();
    let off_half = joined_near(&off_tracker, half.0).expect("rules off: half joins");
    let sus_half = joined_near(&sus_tracker, half.0).expect("suspect mode: half joins");
    assert!(sus_half.frame > off_half.frame, "the half-suspect sticker joins later in suspect mode: {sus_half:?} vs {off_half:?}");
    assert_eq!(sus_half.trusted_sightings, 5);
    assert!(sus_half.suspect_sightings >= 3, "its suspect frames are recorded: {sus_half:?}");
    let off_comb_joins: Vec<u64> = comb_points.iter().filter_map(|p| joined_near(&off_tracker, *p).map(|f| f.frame)).collect();
    assert!(off_comb_joins.len() >= 3, "rules off: comb join frames {off_comb_joins:?}");
    assert!(comb_points.iter().all(|p| joined_near(&sus_tracker, *p).is_none()), "suspect mode: no comb join frames");

    // Poses use at least as many inliers per frame on the known markers as rules off. Counted
    // from the observations over the 8 first-map stickers (in both maps from frame 0; the
    // always-suspect sticker is deliberately not in the suspect map, so it is not compared).
    let base_ids = |t: &MarkerTracker| -> std::collections::HashSet<u32> {
        let map = t.map();
        let map = map.lock().unwrap();
        map.markers.iter().filter(|m| base_points.iter().any(|p| p.distance(m.pos()) < 1.5)).map(|m| m.id).collect()
    };
    let per_frame_real = |t: &MarkerTracker| -> Vec<usize> {
        let ids = base_ids(t);
        let obs = t.observations();
        let obs = obs.lock().unwrap();
        obs.iter().map(|o| o.markers.iter().filter(|(id, ..)| ids.contains(id)).count()).collect()
    };
    let (off_real, sus_real) = (per_frame_real(&off_tracker), per_frame_real(&sus_tracker));
    for (i, (&a, &b)) in off_real.iter().zip(&sus_real).enumerate() {
        assert!(b >= a, "frame {i}: suspect mode matches {b} real markers, rules off {a} (off {off_real:?}, sus {sus_real:?})");
    }

    // Point 4 of the brief, measured: suspect-matched detections refine known markers at full
    // weight - the final map positions of the 8 first-map stickers against their true places.
    let err_of = |map: &MarkerMap| -> (f32, f32) {
        let errs: Vec<f32> = base_points.iter().map(|p| map.markers.iter().map(|m| m.pos().distance(*p)).fold(f32::MAX, f32::min)).collect();
        (errs.iter().sum::<f32>() / errs.len() as f32, errs.iter().copied().fold(0.0f32, f32::max))
    };
    let (off_mean, off_max) = err_of(&off_map);
    let (sus_mean, sus_max) = err_of(&sus_map);
    eprintln!(
        "rendered 28f: rules off map {} (comb {off_comb}, joins {off_comb_joins:?}) max pose err {off_err:.3} mm, sticker position err mean {off_mean:.3} max {off_max:.3} mm | suspect map {} max pose err {sus_err:.3} mm, sticker err mean {sus_mean:.3} max {sus_max:.3} mm | half joins frame {} (rules off {}) with {}/{} trusted/suspect sightings | real matches per frame off {off_real:?} sus {sus_real:?}",
        off_map.len(),
        sus_map.len(),
        sus_half.frame,
        off_half.frame,
        sus_half.trusted_sightings,
        sus_half.suspect_sightings
    );
    assert!(sus_err < 0.5, "suspect mode pose error {sus_err:.3} mm");
    assert!(sus_max < 1.0, "suspect mode sticker position error {sus_max:.3} mm (refinement at full weight)");
}

