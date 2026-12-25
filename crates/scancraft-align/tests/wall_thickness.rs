//! How sure a placement through a wall is of its thickness, and what a measured thickness does
//! (`docs/reports/2026-12-24-wall-thickness.md`).

use glam::{DVec3, Quat, Vec3};
use scancraft_align::synthetic::{cover_passes, thin_sheet_passes, SheetKind};
use scancraft_align::graph::{agree_on_walls, solve_graph};
use scancraft_align::quality::QualityConfig;
use scancraft_align::{align_all, align_robust, compose, evaluate, fit_from, probe, refine_global, rigid, rms_displacement_on, rotation_angle, settle_on_wall, EdgeState, GraphConfig, GraphEdge, HandFitConfig, PassCloud, RefineConfig, RefineInput, RobustConfig, ThicknessRange, ThinWallConfig, ThroughWall, Verdict, WallPair};
use scancraft_core::Transform;

const ALL: (f32, f32) = (0.8, 8.0);

/// (degrees, mm RMS) between two poses of `pass`.
fn error(a: &Transform, b: &Transform, pass: &PassCloud) -> (f32, f32) {
    (rotation_angle(a.rotation, b.rotation).to_degrees(), rms_displacement_on(a, b, &probe(&pass.points, 2000)))
}

/// The pass with a shape error of `rms_mm` over the whole sheet: the one its thickness follows most and its
/// pose not at all, i.e. how much closer each piece comes when the sheet is moved along the mean normal,
/// less what turning and moving it could undo.
fn bent(mut pass: PassCloud, rms_mm: f32) -> PassCloud {
    let n = pass.points.len() as f64;
    let centre = pass.points.iter().map(|p| p.0.as_dvec3()).sum::<DVec3>() / n;
    let columns = |p: Vec3, m: Vec3| -> [f64; 7] {
        let (p, m) = ((p.as_dvec3() - centre) / 80.0, m.as_dvec3());
        let w = p.cross(m);
        [w.x, w.y, w.z, m.x, m.y, m.z, 1.0]
    };
    let mut basis: Vec<Vec<f64>> = (0..7).map(|k| pass.points.iter().map(|&(p, m)| columns(p, m)[k]).collect()).collect();
    let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
    for k in 0..7 {
        // Twice: once leaves rounding errors behind.
        for i in (0..k).chain(0..k) {
            let along = dot(&basis[k], &basis[i]) / dot(&basis[i], &basis[i]).max(1e-12);
            let (done, rest) = basis.split_at_mut(k);
            rest[0].iter_mut().zip(&done[i]).for_each(|(x, y)| *x -= along * y);
        }
    }
    let scale = f64::from(rms_mm) / (dot(&basis[6], &basis[6]) / n).sqrt();
    for ((p, normal), e) in pass.points.iter_mut().zip(&basis[6]) {
        *p += *normal * (e * scale) as f32;
    }
    pass
}

/// A bent sheet 3.7 mm thick, one scan `rms_mm` off in its shape: (moving pass, target, target <- moving).
fn bend(kind: SheetKind, rms_mm: f32) -> (PassCloud, PassCloud, Transform) {
    let (top, bottom, pose) = thin_sheet_passes(kind, 3.7, 0.06, 4.0, 11);
    (bent(bottom, rms_mm), top, pose.inverse())
}

fn typed(mm: f32) -> RobustConfig {
    RobustConfig { thin_wall: Some(ThinWallConfig { known_mm: Some(mm), ..Default::default() }), ..Default::default() }
}

/// 0.04 mm in the shape of one scan are more than a millimetre in the thickness, and nothing in the fit
/// shows it: the placement is a guess, and says between which thicknesses.
#[test]
fn a_gentle_bend_is_a_guess_with_a_range_that_holds_the_truth() {
    let (moving, target, truth) = bend(SheetKind::Dome, 0.04);
    let there = align_robust(&moving, &target, &RobustConfig::default()).expect("there");
    let back = align_robust(&target, &moving, &RobustConfig::default()).expect("back");
    let (a, b) = (there.best.through_wall.expect("a wall"), back.best.through_wall.expect("a wall"));
    eprintln!("there {a:?} {:?}\nback  {b:?} {:?}", error(&there.transform(), &truth, &moving), error(&back.transform().inverse(), &truth, &moving));
    assert!((a.thickness_mm - 3.7).abs() > 0.5, "premise: the best fit is well off, {:.2} mm", a.thickness_mm);
    for (r, w) in [(&there, a), (&back, b)] {
        assert_eq!(r.verdict(), Verdict::Good, "premise: the fit itself looks Good");
        assert!(w.solid(), "premise: the faces belong together: {w:?}");
        assert!(!w.decided() && !w.settled(), "sold as measured: {w:?}");
        let (low, high) = w.range_mm.expect("a range");
        assert!(low <= 3.7 && 3.7 <= high, "{low:.2} to {high:.2} mm does not hold 3.7");
    }
    // Whichever pass is moved.
    assert!((a.thickness_mm - b.thickness_mm).abs() < 0.1, "{:.2} there, {:.2} back", a.thickness_mm, b.thickness_mm);
    let gap = error(&there.transform(), &back.transform().inverse(), &moving);
    assert!(gap.0 < 0.1 && gap.1 < 0.2, "the two directions are {gap:?} apart");
}

/// The thickness measured on the part: held, and the pass lies where it belongs, also sideways. The fold
/// with the shape error, along which only the outlines say where the pass belongs; the dome without it
/// (it is nearly a ball, on which 0.04 mm in the shape are 1 mm sideways, whatever the thickness).
#[test]
fn a_measured_thickness_is_held_and_the_pass_placed_right() {
    for (kind, rms_mm) in [(SheetKind::VFold, 0.04), (SheetKind::Dome, 0.0)] {
        let (moving, target, truth) = bend(kind, rms_mm);
        let r = align_robust(&moving, &target, &typed(3.7)).expect("placed");
        let wall = r.best.through_wall.expect("a wall");
        let off = error(&r.transform(), &truth, &moving);
        eprintln!("{kind:?}: {off:?} {wall:?}");
        assert!((wall.thickness_mm - 3.7).abs() <= 0.1, "{kind:?}: {:.2} mm", wall.thickness_mm);
        assert_eq!(wall.given_mm, Some(3.7));
        assert!(off.0 < 0.1 && off.1 < 0.2, "{kind:?}: {off:?}");
        assert!(r.verdict() == Verdict::Good && r.consistent && wall.settled(), "{kind:?}: {:?} {wall:?}", r.verdict());
    }
}

/// A shape with enough different facings tells its thickness, whatever the 0.04 mm: placed as surely as
/// ever. A thickness it excludes stays a guess, typed or not.
#[test]
fn a_shape_that_tells_the_thickness_is_settled() {
    let (moving, target, truth) = bend(SheetKind::Tray, 0.04);
    let r = align_robust(&moving, &target, &RobustConfig::default()).expect("placed");
    let wall = r.best.through_wall.expect("a wall");
    let off = error(&r.transform(), &truth, &moving);
    eprintln!("{off:?} {wall:?}");
    assert!(r.verdict() == Verdict::Good && r.consistent && wall.settled(), "{wall:?}");
    assert!((wall.thickness_mm - 3.7).abs() < 0.5 && off.0 < 0.2 && off.1 < 0.6, "{:.2} mm, {off:?}", wall.thickness_mm);
    let (low, high) = wall.range_mm.expect("a range");
    assert!(low <= 3.7 && 3.7 <= high, "{low:.2} to {high:.2}");
    let wrong = ThroughWall { thickness_mm: 6.0, given_mm: Some(6.0), ..wall };
    assert!(!wrong.settled() && wrong.contradicts_given() == Some((low, high)), "{wrong:?}");
    assert!(ThroughWall { thickness_mm: 3.6, given_mm: Some(3.6), ..wall }.settled());
}

/// Openings on both flanks of a fold, their side walls seen by both scans: those lie on each other
/// whatever the thickness, and decide it.
#[test]
fn openings_seen_by_both_scans_decide_the_thickness() {
    let (mut moving, mut target, truth) = bend(SheetKind::VFold, 0.04);
    let pair = WallPair::new(&moving, &target);
    let without = pair.measure(&truth, 3.0).expect("paired").within(ALL);
    assert!(!without.decided() && (without.value_mm - 3.7).abs() > 0.5, "premise: open without them, {without:?}");
    let back = truth.inverse();
    for (x, y) in [(-70.0f32, -40.0f32), (-70.0, 45.0), (15.0, -45.0), (15.0, 30.0), (60.0, -20.0)] {
        let &(centre, axis) = target.points.iter().min_by(|a, b| (a.0.truncate() - glam::Vec2::new(x, y)).length().total_cmp(&(b.0.truncate() - glam::Vec2::new(x, y)).length())).expect("a point");
        // The noise of one normal would tilt the whole opening.
        let axis = target.points.iter().filter(|p| p.0.distance(centre) < 8.0).map(|p| p.1).sum::<Vec3>().normalize_or(axis);
        let inside = |p: Vec3| (p - centre).reject_from(axis).length() < 9.0 && p.distance(centre) < 15.0;
        target.points.retain(|p| !inside(p.0));
        moving.points.retain(|p| !inside(truth.transform_point3(p.0)));
        let (u, v) = axis.any_orthonormal_pair();
        for turn in 0..80 {
            let (s, c) = (turn as f32 / 80.0 * std::f32::consts::TAU).sin_cos();
            let out = u * c + v * s;
            for deep in 0..6 {
                let p = centre + out * 9.0 - axis * (3.7 * (deep as f32 + 0.5) / 6.0);
                target.points.push((p, -out));
                moving.points.push((back.transform_point3(p), back.rotation * -out));
            }
        }
    }
    let evidence = WallPair::new(&moving, &target).measure(&truth, 3.0).expect("paired");
    let with = evidence.within(ALL);
    eprintln!("without {without:?}\nwith {with:?} {evidence:?}");
    assert!(evidence.patches.1 >= 10, "side walls of both scans are paired: {:?}", evidence.patches);
    assert!(with.decided() && (with.value_mm - 3.7).abs() < 0.3, "{with:?}");
    assert!(with.low_mm <= 3.7 && 3.7 <= with.high_mm);
}

/// The two halves of a pass, sharing a strip `strip` mm wide along x, the second one moved by `by`.
fn halves(pass: &PassCloud, strip: f32, by: &Transform) -> [PassCloud; 2] {
    let middle = pass.points.iter().map(|p| p.0.x).sum::<f32>() / pass.points.len() as f32;
    let part = |keep: &dyn Fn(f32) -> bool| PassCloud { points: pass.points.iter().filter(|p| keep(p.0.x - middle)).copied().collect(), ..Default::default() };
    let (a, b) = (part(&|x| x < strip), part(&|x| x > -strip));
    [a, PassCloud { points: b.points.iter().map(|&(p, n)| (by.transform_point3(p), by.rotation * n)).collect(), ..Default::default() }]
}

fn through(from: usize, to: usize, transform: Transform, wall: ThroughWall, config: &GraphConfig) -> GraphEdge {
    let mut e = GraphEdge::new(from, to, Err(scancraft_align::AlignError::NotFound), config);
    (e.transform, e.verdict, e.consistent, e.score, e.through_wall, e.state) = (Some(transform), Verdict::Good, true, 0.6, Some(wall), EdgeState::Kept);
    e
}

/// Two passes of one face hold each other; each of them read the wall to the third pass for itself. One
/// wall has one thickness: both are placed at it, so the loop closes instead of one of them being
/// thrown out.
#[test]
fn pairs_across_one_wall_are_placed_at_one_thickness() {
    let (top, bottom, pose) = thin_sheet_passes(SheetKind::Dome, 3.7, 0.06, 4.0, 11);
    let by = rigid(Quat::from_rotation_z(0.4), Vec3::new(30.0, -20.0, 5.0));
    let [left, right] = halves(&bottom, 40.0, &by);
    let passes = [top, left, right];
    let truth = [pose.inverse(), compose(&pose.inverse(), &by.inverse())];
    let config = GraphConfig::default();
    let wall = |thickness_mm: f32, low: f32, high: f32| ThroughWall { thickness_mm, spread_mm: 0.1, fraction: 0.9, reverse_fraction: 0.6, supporting: 3, tried: 3, range_mm: Some((low, high)), given_mm: None, between_mm: None, sideways_mm: None };
    let at = |k: usize, mm: f32| WallPair::new(&passes[k], &passes[0]).hold(&truth[k - 1], mm);
    let overlap = || {
        let mut e = through(2, 1, by.inverse(), wall(1.0, 0.8, 8.0), &config);
        e.through_wall = None;
        e
    };
    let mut edges = vec![through(1, 0, at(1, 2.4), wall(2.4, 0.9, 6.0), &config), through(2, 0, at(2, 3.4), wall(3.4, 1.8, 6.5), &config), overlap()];
    let apart = solve_graph(&passes, 0, edges.clone(), &config);
    assert!(apart.edges.iter().any(|e| !e.accepted()), "premise: as they were read the loop does not close");
    agree_on_walls(&passes, &mut edges, &config);
    let walls: Vec<ThroughWall> = edges.iter().filter_map(|e| e.through_wall).collect();
    eprintln!("{walls:?}");
    assert_eq!(walls.len(), 2);
    assert!((walls[0].thickness_mm - walls[1].thickness_mm).abs() < 0.05, "{walls:?}");
    assert!((2.4..=3.4).contains(&walls[0].thickness_mm), "{walls:?}");
    // The surer reading was possible by the other one: its range holds for both.
    assert!(walls.iter().all(|w| w.range_mm == Some((1.8, 6.5))), "{walls:?}");
    let graph = solve_graph(&passes, 0, edges, &config);
    assert!(graph.edges.iter().all(|e| e.accepted()), "{:?}", graph.cycles);
    for (k, truth) in truth.iter().enumerate() {
        let off = error(&graph.poses[k + 1].expect("placed"), truth, &passes[k + 1]);
        // As far off as the common thickness is, and a little sideways.
        assert!(off.0 < 0.4 && off.1 < 1.5, "pass {}: {off:?}", k + 1);
    }
}

/// Two readings that exclude each other, and a way through a third pass that shows another thickness:
/// neither is picked silently, the range spans them.
#[test]
fn ways_that_disagree_widen_the_range() {
    let (top, bottom, pose) = thin_sheet_passes(SheetKind::Dome, 3.7, 0.06, 4.0, 11);
    let [left, right] = halves(&bottom, 40.0, &Transform::default());
    let passes = [top, left, right];
    let config = GraphConfig::default();
    let sure = |thickness_mm: f32| ThroughWall { thickness_mm, spread_mm: 0.1, fraction: 0.9, reverse_fraction: 0.6, supporting: 3, tried: 3, range_mm: Some((thickness_mm - 0.4, thickness_mm + 0.4)), given_mm: None, between_mm: None, sideways_mm: None };
    let at = |k: usize, mm: f32| WallPair::new(&passes[k], &passes[0]).hold(&pose.inverse(), mm);
    let overlap = |lift: f32| {
        let mut e = through(2, 1, rigid(Quat::IDENTITY, Vec3::new(0.0, 0.0, lift)), sure(3.7), &config);
        e.through_wall = None;
        e
    };
    let mut edges = vec![through(1, 0, at(1, 2.5), sure(2.5), &config), through(2, 0, at(2, 4.5), sure(4.5), &config), overlap(0.0)];
    assert!(edges.iter().filter_map(|e| e.through_wall).all(|w| w.settled()), "premise: each is sure of itself");
    agree_on_walls(&passes, &mut edges, &config);
    for w in edges.iter().filter_map(|e| e.through_wall) {
        let (low, high) = w.range_mm.expect("a range");
        assert!(low <= 2.1 && high >= 4.9 && !w.settled(), "{w:?}");
    }
    // One reading through the wall; the other half hangs on it by an overlap that is 1.5 mm off, so
    // through that half the wall is as much thicker or thinner.
    let graph = solve_graph(&passes, 0, vec![through(1, 0, at(1, 3.7), sure(3.7), &config), overlap(1.5)], &config);
    let w = graph.edge(0, 1).and_then(|e| e.through_wall).expect("the wall edge");
    let (low, high) = w.range_mm.expect("a range");
    eprintln!("{w:?}, composed {:?}", graph.composed.iter().map(|c| c.quality.and_then(|q| q.wall())).collect::<Vec<_>>());
    assert!(low < 2.7 || high > 4.7, "the third pass shows another thickness: {w:?}");
    assert!(!w.settled());
    // With the overlap right, both ways show one thickness and the reading stays as sure as it was.
    let graph = solve_graph(&passes, 0, vec![through(1, 0, at(1, 3.7), sure(3.7), &config), overlap(0.0)], &config);
    assert!(graph.edge(0, 1).and_then(|e| e.through_wall).expect("the wall edge").settled());
}

/// Align All of a gently bent sheet, the back scanned in two passes: with nothing given the wall is a
/// guess, with the thickness given it is held, for every pair across it.
#[test]
fn align_all_holds_a_measured_thickness() {
    let (moving, target, truth) = bend(SheetKind::Dome, 0.04);
    let by = rigid(Quat::from_rotation_z(0.4), Vec3::new(30.0, -20.0, 5.0));
    let [left, right] = halves(&moving, 45.0, &by);
    let passes = [target, left, right];
    let config = GraphConfig { robust: typed(3.7), ..Default::default() };
    let graph = align_all(&passes, 0, &config);
    assert!(graph.connected(), "{:?}", graph.unconnected);
    let walls: Vec<ThroughWall> = graph.edges.iter().filter(|e| e.accepted()).filter_map(|e| e.through_wall).collect();
    let off = [error(&graph.poses[1].expect("placed"), &truth, &passes[1]), error(&graph.poses[2].expect("placed"), &compose(&truth, &by.inverse()), &passes[2])];
    eprintln!("{walls:?} {off:?}");
    assert!(!walls.is_empty() && walls.iter().all(|w| (w.thickness_mm - 3.7).abs() <= 0.1 && w.given_mm == Some(3.7)), "{walls:?}");
    // A dome is nearly a ball: the 0.04 mm in the shape are 1 mm sideways.
    assert!(off.iter().all(|o| o.0 < 0.5 && o.1 < 1.2), "{off:?}");
}

/// The same with a thickness the shape excludes. Every way across the wall shows the typed thickness,
/// because every pair is placed at it: that is no evidence for it.
#[test]
fn align_all_tells_that_the_scans_exclude_a_typed_thickness() {
    let (moving, target, _) = bend(SheetKind::Tray, 0.02);
    let by = rigid(Quat::from_rotation_z(0.4), Vec3::new(30.0, -20.0, 5.0));
    let [left, right] = halves(&moving, 45.0, &by);
    let graph = align_all(&[target, left, right], 0, &GraphConfig { robust: typed(6.5), ..Default::default() });
    let walls: Vec<ThroughWall> = graph.edges.iter().filter(|e| e.accepted()).filter_map(|e| e.through_wall).collect();
    eprintln!("{walls:?}");
    assert!(!walls.is_empty() && walls.iter().all(|w| w.given_mm == Some(6.5)), "premise: placed through the wall, {walls:?}");
    for w in walls {
        let (low, high) = w.contradicts_given().unwrap_or_else(|| panic!("6.5 mm fits, it says: {w:?}"));
        assert!(!w.settled() && low <= 3.7 && 3.7 <= high && high < 6.0, "{w:?}");
    }
}

/// What several pairs across one wall allow together does not reach out to the thickness typed for them.
#[test]
fn a_typed_thickness_is_no_reading_of_the_wall() {
    let wall = |low: f32, high: f32| ThroughWall { thickness_mm: 6.5, spread_mm: 0.1, fraction: 0.9, reverse_fraction: 0.9, supporting: 3, tried: 3, range_mm: Some((low, high)), given_mm: Some(6.5), between_mm: None, sideways_mm: None };
    let config = GraphConfig { robust: typed(6.5), ..Default::default() };
    let mut overlap = through(2, 1, Transform::default(), wall(1.0, 2.0), &config);
    overlap.through_wall = None;
    let at = Transform::default();
    let mut edges = vec![through(1, 0, at, wall(3.4, 4.5), &config), through(2, 0, at, wall(3.2, 4.8), &config), overlap];
    agree_on_walls(&[PassCloud::default(), PassCloud::default(), PassCloud::default()], &mut edges, &config);
    for w in edges.iter().filter_map(|e| e.through_wall) {
        assert_eq!((w.range_mm, w.contradicts_given()), (Some((3.4, 4.5)), Some((3.4, 4.5))), "{w:?}");
        assert!(!w.settled());
    }
}

/// Align All itself puts the pairs across one wall at one thickness, with nothing typed: one of the two
/// scans of the back is off in its shape, so each of them alone reads another one.
#[test]
fn align_all_finds_one_thickness_for_one_wall() {
    let (one, target, _) = bend(SheetKind::Dome, 0.04);
    let other = bend(SheetKind::Dome, 0.0).0;
    let config = GraphConfig::default();
    let alone = [&one, &other].map(|p| align_robust(p, &target, &config.robust).expect("placed").best.through_wall.expect("a wall").thickness_mm);
    let graph = align_all(&[target, one, other], 0, &config);
    // Both pairs, also when the loop throws one out (the shape error moved it along the wall as well).
    let walls: Vec<ThroughWall> = graph.edges.iter().filter_map(|e| e.through_wall).collect();
    eprintln!("alone {alone:?}, together {walls:?}, {:?}", graph.edges.iter().map(|e| (e.from, e.to, e.verdict, &e.state)).collect::<Vec<_>>());
    assert!((alone[0] - alone[1]).abs() > 0.5, "premise: each reads another thickness, {alone:?}");
    assert_eq!(walls.len(), 2, "premise: the two backs hold each other and both face the front, {walls:?}");
    assert!((walls[0].thickness_mm - walls[1].thickness_mm).abs() < 0.05 && walls[0].range_mm == walls[1].range_mm, "{walls:?}");
}

/// A sheet slides nearly freely on its own shape: how far, is told with the placement, also when the
/// thickness is right. A part with steps does not.
#[test]
fn how_far_a_pass_may_lie_along_the_wall_is_told() {
    // A dome is nearly a ball: 0.04 mm in its shape carry the pass a millimetre along it, the wall as measured.
    let (moving, target, truth) = bend(SheetKind::Dome, 0.04);
    let r = align_robust(&moving, &target, &typed(3.7)).expect("placed");
    let wall = r.best.through_wall.expect("a wall");
    let off = error(&r.transform(), &truth, &moving);
    eprintln!("{off:?} {wall:?}");
    assert!((wall.thickness_mm - 3.7).abs() < 0.1 && wall.settled() && off.1 > 0.7, "premise: the right wall at the wrong place, {off:?} {wall:?}");
    let told = wall.sideways_mm.expect("measured");
    assert!(told > 1.0 && told > off.1, "{told:.2} mm told, {off:?}");
    let (moving, target, truth) = bend(SheetKind::Tray, 0.04);
    let steps = WallPair::new(&moving, &target).sideways(&truth, 3.7).expect("measured");
    assert!(steps < 0.7, "a tray holds it, {steps:.2} mm told");
}

/// A pass the user moved by hand and had fitted: through a wall the fit says no more about the thickness
/// than Align does. A measured one stays, and without one the range is told.
#[test]
fn a_fit_by_hand_through_a_wall_keeps_the_measured_thickness() {
    let (moving, target, truth) = bend(SheetKind::Dome, 0.04);
    let start = compose(&rigid(Quat::IDENTITY, Vec3::new(1.0, -1.0, 0.5)), &truth);
    let targets = [target];
    let place = |known_mm: Option<f32>| {
        let fit = fit_from(&moving, &targets, &start, None, &HandFitConfig { known_mm, ..HandFitConfig::moved() }).expect("fitted");
        let c = fit.fitted.expect("held");
        eprintln!("{known_mm:?}: {:?} {:?}", error(&c.alignment.transform, &truth, &moving), c.through_wall);
        c
    };
    let c = place(Some(3.7));
    let wall = c.through_wall.expect("a wall");
    assert!((wall.thickness_mm - 3.7).abs() < 0.1 && wall.given_mm == Some(3.7) && wall.settled(), "{wall:?}");
    let c = place(None);
    let wall = c.through_wall.expect("a wall");
    let (low, high) = wall.range_mm.expect("read");
    assert!(!wall.settled() && low <= 3.7 && 3.7 <= high, "{wall:?}");
    // The same from any other start, a placement from point pairs for example.
    let c = settle_on_wall(&moving, &targets[0], &start, Some(3.7)).expect("on the wall");
    assert!(c.through_wall.is_some_and(|w| (w.thickness_mm - 3.7).abs() < 0.1 && w.settled()), "{:?}", c.through_wall);
}

/// Two scans of a cover that share a band of its outside and show both sides of its wall: the band holds the
/// pass, and says how thick the wall is better than the faces do. The fit is left as it was.
#[test]
fn a_fit_by_hand_on_shared_surface_reads_no_wall() {
    let (passes, poses) = cover_passes(3.0);
    let truth = compose(&poses[2], &poses[0].inverse());
    let targets = [passes[2].clone()];
    let start = compose(&rigid(Quat::IDENTITY, Vec3::new(0.5, -0.5, 0.5)), &truth);
    let fit = fit_from(&passes[0], &targets, &start, None, &HandFitConfig { known_mm: Some(5.0), ..HandFitConfig::moved() }).expect("fitted");
    let c = fit.fitted.expect("held");
    let q = c.alignment.quality;
    let off = error(&c.alignment.transform, &truth, &passes[0]);
    eprintln!("{off:?} {q:?}");
    assert!(q.wall().is_some_and(|w| w.pairs > q.inliers) && q.overlap > 0.2, "premise: more wall than shared surface, {q:?}");
    assert!(c.through_wall.is_none() && off.0 < 0.1 && off.1 < 0.2, "{off:?} {:?}", c.through_wall);
    assert!(settle_on_wall(&passes[0], &targets[0], &truth, Some(5.0)).is_none());
}

/// Refining all passes together keeps the wall as thick as the placement has it; left free the fit lets
/// it go on a gentle bend.
#[test]
fn refining_together_keeps_the_thickness_of_a_wall() {
    let (moving, target, truth) = bend(SheetKind::Dome, 0.04);
    let placed = WallPair::new(&moving, &target).hold(&truth, 3.7);
    let gap = |hold_walls: bool| {
        let inputs = [RefineInput { cloud: &target, pose: Transform::default(), fixed: true }, RefineInput { cloud: &moving, pose: placed, fixed: false }];
        let r = refine_global(&inputs, &RefineConfig { shell: true, hold_walls, huber_mm: Some(1.0), ..Default::default() });
        let q = evaluate(&moving, &target, &r.poses[1], QualityConfig::for_sample(1.5));
        q.wall().expect("a wall").thickness_mm()
    };
    let (free, held) = (gap(false), gap(true));
    eprintln!("free {free:.2} mm, held {held:.2} mm");
    assert!((held - 3.7).abs() < 0.1, "held: {held:.2} mm");
    assert!((free - 3.7).abs() > 0.3, "premise: left free it drifts, {free:.2} mm");
}

#[test]
fn a_range_joined_from_two_directions_is_no_surer_than_the_surer_one() {
    let r = |value_mm: f32, half: f32| ThicknessRange { value_mm, low_mm: value_mm - half, high_mm: value_mm + half };
    let joined = r(3.0, 0.5).joined(&r(3.1, 0.6));
    assert!(joined.low_mm <= 2.5 && joined.high_mm >= 3.5, "{joined:?}");
}

/// The Case A shape built by hand, so no rounding decides it: three passes, the overlap 1->2
/// wrong and confirmed only by the seeded reverse ICP, the wall pair 0->2 right and found in
/// both directions. The tree must follow the evidence: 0->2 places pass 2, 1->2 is thrown out as
/// a broken cycle, and nothing is contested (the rejected pair was the weaker evidence).
#[test]
fn a_pair_confirmed_in_both_directions_places_before_one_confirmed_by_the_reverse_fit_only() {
    let cloud = PassCloud { points: scancraft_align::synthetic::object(4.0), ..Default::default() };
    let passes = vec![cloud; 3];
    let truth: Vec<Transform> = (0..3).map(|k| rigid(Quat::from_rotation_z(0.5 * k as f32), Vec3::new(30.0 * k as f32, -5.0, 2.0 * k as f32))).collect();
    let rel = |a: usize, b: usize| compose(&truth[b].inverse(), &truth[a]);
    let config = GraphConfig::default();
    let wall = ThroughWall { thickness_mm: 3.7, spread_mm: 0.1, fraction: 0.9, reverse_fraction: 0.9, supporting: 3, tried: 3, range_mm: Some((3.4, 4.0)), given_mm: Some(3.7), between_mm: None, sideways_mm: None };
    let edge = |from: usize, to: usize, t: Transform, score: f32, consistency: scancraft_align::Consistency, wall: Option<ThroughWall>| {
        let mut e = GraphEdge::new(from, to, Err(scancraft_align::AlignError::NotFound), &config);
        (e.transform, e.verdict, e.consistency, e.consistent, e.score, e.through_wall, e.state) = (Some(t), Verdict::Good, consistency, true, score, wall, EdgeState::Kept);
        e
    };
    let off = compose(&rigid(Quat::from_rotation_z(2.0f32.to_radians()), Vec3::new(8.0, 0.0, 0.0)), &rel(1, 2));
    let edges = vec![
        edge(0, 1, rel(0, 1), 0.851, scancraft_align::Consistency::BothDirections, Some(wall)),
        edge(1, 2, off, 0.712, scancraft_align::Consistency::ReverseIcp, None),
        edge(0, 2, rel(0, 2), 0.850, scancraft_align::Consistency::BothDirections, Some(wall)),
    ];
    let result = solve_graph(&passes, 0, edges, &config);
    assert_eq!(result.edge(0, 2).map(|e| e.state.clone()), Some(EdgeState::Tree), "{:?}", result.cycles);
    assert_eq!(result.edge(1, 2).map(|e| e.state.clone()), Some(EdgeState::Rejected(scancraft_align::Rejection::Cycle)), "{:?}", result.cycles);
    assert_eq!(result.parents[2], Some(0), "pass 2 placed through the pair confirmed in both directions");
    let pose = result.poses[2].expect("placed");
    let expected = rel(2, 0);
    let points: Vec<Vec3> = passes[2].points.iter().map(|p| p.0).collect();
    assert!(rotation_angle(pose.rotation, expected.rotation) < 1e-3 && scancraft_align::displacement_on(&pose, &expected, &points) < 1e-2, "pass 2 where the right pair puts it");
    assert!(!result.is_contested(1) && !result.is_contested(2), "the rejected pair was the weaker evidence: nothing is contested");
}

/// A pass placed through a weak pair that a Good, confirmed pair contradicts is contested, never
/// Good. Built by hand: the strong pair 0->2 is right but lies in two broken cycles (the wrong
/// weak pairs 1->2 and 2->3), so the cycle rule throws it out; the tree then places pass 2
/// through the weak wrong 1->2, and 0->2 says pass 2 lies elsewhere. Passes 1 and 3 are right
/// and stay uncontested. Pass 4 hangs on the contested pass 2 (placed through the Good pair
/// 2->4), so the doubt travels down to it too.
#[test]
fn a_pass_contradicted_by_a_good_confirmed_pair_is_contested() {
    let cloud = PassCloud { points: scancraft_align::synthetic::object(4.0), ..Default::default() };
    let passes = vec![cloud; 5];
    let truth: Vec<Transform> = (0..5).map(|k| rigid(Quat::from_rotation_z(0.5 * k as f32), Vec3::new(30.0 * k as f32, -5.0, 2.0 * k as f32))).collect();
    let rel = |a: usize, b: usize| compose(&truth[b].inverse(), &truth[a]);
    let config = GraphConfig::default();
    let edge = |from: usize, to: usize, t: Transform, score: f32, consistency: scancraft_align::Consistency| {
        let mut e = GraphEdge::new(from, to, Err(scancraft_align::AlignError::NotFound), &config);
        (e.transform, e.verdict, e.consistency, e.consistent, e.score, e.state) = (Some(t), Verdict::Good, consistency, true, score, EdgeState::Kept);
        e
    };
    let delta = rigid(Quat::from_rotation_z(2.0f32.to_radians()), Vec3::new(8.0, 0.0, 0.0));
    let e01 = edge(0, 1, rel(0, 1), 0.90, scancraft_align::Consistency::BothDirections);
    let e12 = edge(1, 2, compose(&delta, &rel(1, 2)), 0.99, scancraft_align::Consistency::ReverseIcp);
    let e02 = edge(0, 2, rel(0, 2), 0.80, scancraft_align::Consistency::BothDirections);
    let e03 = edge(0, 3, rel(0, 3), 0.60, scancraft_align::Consistency::BothDirections);
    let e13 = edge(1, 3, rel(1, 3), 0.50, scancraft_align::Consistency::BothDirections);
    // 2->3 off by the same delta as 1->2, so its loop closes once 1->2 is in the tree.
    let e23 = edge(2, 3, compose(&rel(2, 3), &delta.inverse()), 0.97, scancraft_align::Consistency::ReverseIcp);
    // 2->4 right and Good, the only pair reaching pass 4: pass 4 hangs on pass 2.
    let e24 = edge(2, 4, rel(2, 4), 0.40, scancraft_align::Consistency::BothDirections);
    let result = solve_graph(&passes, 0, vec![e01, e12, e02, e03, e13, e23, e24], &config);
    assert_eq!(result.edge(0, 2).map(|e| e.state.clone()), Some(EdgeState::Rejected(scancraft_align::Rejection::Cycle)), "{:?}", result.cycles);
    assert_eq!(result.edge(1, 2).map(|e| e.state.clone()), Some(EdgeState::Tree), "{:?}", result.cycles);
    assert_eq!(result.parents[2], Some(1), "pass 2 placed through the weak wrong pair");
    assert_eq!(result.parents[4], Some(2), "pass 4 placed through pass 2");
    // Pass 2 is wrong, and the right pair 0->2 says so: contested.
    let pose = result.poses[2].expect("placed");
    let points: Vec<Vec3> = passes[2].points.iter().map(|p| p.0).collect();
    let off = scancraft_align::displacement_on(&pose, &rel(2, 0), &points);
    assert!(off > 5.0, "premise: pass 2 is wrong, {off:.2} mm");
    assert!(result.is_contested(2), "another pair of scans says pass 2 lies elsewhere");
    // The doubt travels down the tree: pass 4 hangs on the contested pass 2 and is contested
    // too, however good its own pair was.
    assert!(result.is_contested(4), "a pass hanging on the contested one is contested too");
    assert!(!result.is_contested(1) && !result.is_contested(3), "passes 1 and 3 are right and uncontested");
    for k in [1usize, 3] {
        let pose = result.poses[k].expect("placed");
        let points: Vec<Vec3> = passes[k].points.iter().map(|p| p.0).collect();
        assert!(scancraft_align::displacement_on(&pose, &rel(k, 0), &points) < 1e-2, "pass {k} right");
    }
}

/// A pass placed through a pair that was not Good itself is a guess, never Good; a pass whose own
/// pair was Good keeps its verdict even when it hangs on one. Built by hand: the tree places
/// pass 1 through the Good pair 0->1, pass 2 through the Fair pair 1->2 (let in by `accept_fair`),
/// and pass 3 through the Good pair 2->3, so pass 3 hangs on the Fair pair one step up but its own
/// pair was Good. No cycle exists, so nothing is rejected.
#[test]
fn a_pass_placed_through_a_pair_that_was_not_good_is_a_guess() {
    let cloud = PassCloud { points: scancraft_align::synthetic::object(4.0), ..Default::default() };
    let passes = vec![cloud; 4];
    let truth: Vec<Transform> = (0..4).map(|k| rigid(Quat::from_rotation_z(0.5 * k as f32), Vec3::new(30.0 * k as f32, -5.0, 2.0 * k as f32))).collect();
    let rel = |a: usize, b: usize| compose(&truth[b].inverse(), &truth[a]);
    let config = GraphConfig::default();
    let edge = |from: usize, to: usize, t: Transform, verdict: Verdict, score: f32| {
        let mut e = GraphEdge::new(from, to, Err(scancraft_align::AlignError::NotFound), &config);
        (e.transform, e.verdict, e.consistency, e.consistent, e.score, e.state) = (Some(t), verdict, scancraft_align::Consistency::BothDirections, true, score, EdgeState::Kept);
        e
    };
    let edges = vec![
        edge(0, 1, rel(0, 1), Verdict::Good, 0.90),
        edge(1, 2, rel(1, 2), Verdict::Fair, 0.30),
        edge(2, 3, rel(2, 3), Verdict::Good, 0.80),
    ];
    let result = solve_graph(&passes, 0, edges, &config);
    assert_eq!(result.parents[1], Some(0));
    assert_eq!(result.parents[2], Some(1), "the Fair pair still places pass 2 (accept_fair)");
    assert_eq!(result.parents[3], Some(2));
    assert!(!result.is_uncertain(1), "pass 1 is placed through a Good pair");
    assert!(result.is_uncertain(2), "pass 2 is placed through a pair that was not Good itself");
    assert!(!result.is_uncertain(3), "pass 3's own pair 2->3 was Good, so it keeps its verdict although it hangs on the guess");
    assert!(!result.is_contested(2) && !result.is_contested(3), "no pair is rejected, so nothing is contested");
}

/// A broken cycle in which every edge rests on equal evidence (Good, found in both directions,
/// clear, an overlap): the cycle rule throws out the lowest-scored pair, and the contradiction
/// is between equals, so nobody knows which side is wrong. Every pass hanging on any edge of
/// the path is in doubt then, and so is a pass below a contested one; a pass placed through
/// none of the path's edges keeps its verdict. Built by hand: the tree places pass 2 through
/// the wrong pair 1->2 (it outscored the right pair 0->2, which the cycle rule rejects), pass 1
/// through the right 0->1, pass 4 through 2->4 below the contested pass 2, and pass 3 through
/// 0->3, off the path.
#[test]
fn an_equal_evidence_contradiction_marks_every_pass_hanging_on_the_path() {
    let cloud = PassCloud { points: scancraft_align::synthetic::object(4.0), ..Default::default() };
    let passes = vec![cloud; 5];
    let truth: Vec<Transform> = (0..5).map(|k| rigid(Quat::from_rotation_z(0.5 * k as f32), Vec3::new(30.0 * k as f32, -5.0, 2.0 * k as f32))).collect();
    let rel = |a: usize, b: usize| compose(&truth[b].inverse(), &truth[a]);
    let config = GraphConfig::default();
    let edge = |from: usize, to: usize, t: Transform, score: f32| {
        let mut e = GraphEdge::new(from, to, Err(scancraft_align::AlignError::NotFound), &config);
        (e.transform, e.verdict, e.consistency, e.consistent, e.score, e.state) = (Some(t), Verdict::Good, scancraft_align::Consistency::BothDirections, true, score, EdgeState::Kept);
        e
    };
    // All five edges Good, confirmed in both directions, clear, an overlap: equal evidence
    // (1, 2, 1, 1), so the scores alone order the tree and the cycle rejection.
    let delta = rigid(Quat::from_rotation_z(4.0f32.to_radians()), Vec3::new(10.0, 0.0, 0.0));
    let edges = vec![
        edge(0, 1, rel(0, 1), 0.90),
        edge(1, 2, compose(&delta, &rel(1, 2)), 0.85),
        edge(0, 2, rel(0, 2), 0.80),
        edge(0, 3, rel(0, 3), 0.95),
        edge(2, 4, rel(2, 4), 0.70),
    ];
    let result = solve_graph(&passes, 0, edges, &config);
    assert_eq!(result.edge(0, 2).map(|e| e.state.clone()), Some(EdgeState::Rejected(scancraft_align::Rejection::Cycle)), "{:?}", result.cycles);
    assert_eq!(result.edge(1, 2).map(|e| e.state.clone()), Some(EdgeState::Tree), "{:?}", result.cycles);
    assert_eq!(result.parents, vec![None, Some(0), Some(1), Some(0), Some(2)]);
    // The rule never moves a pass: pass 2 still sits where the wrong pair put it.
    let points: Vec<Vec3> = passes[2].points.iter().map(|p| p.0).collect();
    let off = scancraft_align::displacement_on(&result.poses[2].expect("placed"), &rel(2, 0), &points);
    assert!(off > 3.0, "premise: pass 2 is wrong, {off:.2} mm");
    // The contradiction is between equals: every pass hanging on any edge of the path is in
    // doubt, and so is a pass hanging on a contested one.
    assert!(result.is_contested(2), "the wrong pass: another pair of scans says it lies elsewhere");
    assert!(result.is_contested(1), "pass 1 hangs on the equal-evidence edge 0->1 of the path");
    assert!(result.is_contested(4), "pass 4 hangs on the contested pass 2");
    // A pass placed through none of the path's edges keeps its verdict, and stays right.
    assert!(!result.is_contested(3) && !result.is_contested(0), "pass 3 is off the path");
    for k in [1usize, 3] {
        let points: Vec<Vec3> = passes[k].points.iter().map(|p| p.0).collect();
        assert!(scancraft_align::displacement_on(&result.poses[k].expect("placed"), &rel(k, 0), &points) < 1e-2, "pass {k} right");
    }
}
