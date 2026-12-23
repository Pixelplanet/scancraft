//! The clear-table route: flat parts beside clutter, raised plates, refused tables, clicks.

use super::*;

const STEP: f32 = 0.7;

/// A scene seen from above, 0.03 mm noise, about 0.7 mm between points.
struct Build {
    s: Scene,
    rng: Lcg,
}

impl Build {
    fn new(seed: u64) -> Self {
        Build { s: Scene::default(), rng: Lcg(seed) }
    }

    fn add(&mut self, part: Part, p: Vec3, n: Vec3) {
        let p = p + n * 0.03 * self.rng.next();
        self.s.add(part, p, n);
    }

    /// The level z over [x0, x1] x [y0, y1] where `inside` says so, facing up (or down).
    fn level(&mut self, part: Part, z: f32, x: [f32; 2], y: [f32; 2], up: f32, inside: impl Fn(Vec2) -> bool) {
        let (nx, ny) = (((x[1] - x[0]) / STEP) as i32, ((y[1] - y[0]) / STEP) as i32);
        for i in 0..=nx {
            for j in 0..=ny {
                let q = Vec2::new(x[0] + i as f32 * STEP, y[0] + j as f32 * STEP);
                if inside(q) {
                    self.add(part, q.extend(z), Vec3::Z * up);
                }
            }
        }
    }

    /// The wall round a circle; `out` 1 for a cylinder, -1 for a hole.
    fn round(&mut self, part: Part, c: Vec2, r: f32, z: [f32; 2], out: f32) {
        let (n, up) = ((std::f32::consts::TAU * r / STEP) as i32, ((z[1] - z[0]) / STEP).ceil() as i32);
        for k in 0..n {
            let a = Vec2::from_angle(k as f32 / n as f32 * std::f32::consts::TAU);
            for h in 0..=up {
                self.add(part, (c + a * r).extend(z[0] + (z[1] - z[0]) * h as f32 / up as f32), (a * out).extend(0.0));
            }
        }
    }

    /// The four sides of a box.
    fn sides(&mut self, part: Part, x: [f32; 2], y: [f32; 2], z: [f32; 2]) {
        let up = ((z[1] - z[0]) / STEP).ceil() as i32;
        for h in 0..=up {
            let z = z[0] + (z[1] - z[0]) * h as f32 / up as f32;
            for i in 0..=((x[1] - x[0]) / STEP) as i32 {
                let px = x[0] + i as f32 * STEP;
                self.add(part, Vec3::new(px, y[0], z), -Vec3::Y);
                self.add(part, Vec3::new(px, y[1], z), Vec3::Y);
            }
            for j in 0..=((y[1] - y[0]) / STEP) as i32 {
                let py = y[0] + j as f32 * STEP;
                self.add(part, Vec3::new(x[0], py, z), -Vec3::X);
                self.add(part, Vec3::new(x[1], py, z), Vec3::X);
            }
        }
    }

    fn block(&mut self, part: Part, x: [f32; 2], y: [f32; 2], z: [f32; 2]) {
        self.level(part, z[1], x, y, 1.0, |_| true);
        self.sides(part, x, y, z);
    }
}

/// Holes of 4 mm on a 7 mm pitch over a 90 x 60 mm plate.
fn holes() -> Vec<Vec2> {
    (0..11).flat_map(|i| (0..7).map(move |j| Vec2::new(-35.0 + 7.0 * i as f32, -21.0 + 7.0 * j as f32))).collect()
}

/// A 90 x 60 x 2 mm perforated plate (its middle at the origin, on a table at z = 0 seen 25 mm round
/// it and through the holes); with a 22 x 14 x 12 mm marker block `gap` mm beside it.
fn perforated(gap: Option<f32>) -> Scene {
    let mut b = Build::new(11);
    let holes = holes();
    let in_hole = |q: Vec2, r: f32| holes.iter().any(|h| h.distance_squared(q) < r * r);
    let on_plate = |q: Vec2| q.x.abs() <= 45.0 && q.y.abs() <= 30.0;
    let block = gap.map(|g| ([45.0 + g, 67.0 + g], [-20.0, -6.0]));
    let under_block = |q: Vec2| block.is_some_and(|(x, y)| (x[0]..=x[1]).contains(&q.x) && (y[0]..=y[1]).contains(&q.y));
    b.level(Part::Table, 0.0, [-72.0, 72.0], [-56.0, 56.0], 1.0, |q| !under_block(q) && (!on_plate(q) || in_hole(q, 1.4)));
    b.level(Part::Object, 2.0, [-45.0, 45.0], [-30.0, 30.0], 1.0, |q| !in_hole(q, 2.0));
    b.sides(Part::Object, [-45.0, 45.0], [-30.0, 30.0], [0.05, 2.0]);
    for h in &holes {
        b.round(Part::Object, *h, 2.0, [0.05, 2.0], -1.0);
    }
    if let Some((x, y)) = block {
        b.block(Part::Marker, x, y, [0.05, 12.0]);
    }
    b.s
}

fn check(s: &Scene, seeds: Option<&Seeds>) -> Checked {
    segment_object_checked(&s.points, Some(&s.normals), &SegmentConfig::default(), seeds, None)
}

/// Part points with no kept part point within 1 mm.
fn lost(s: &Scene, seg: &Segmentation, part: Part) -> usize {
    let kept = PointGrid::new(&s.points, (0..s.points.len()).filter(|&i| s.parts[i] == part && seg.labels[i] == SegmentLabel::Object), 1.0);
    (0..s.points.len()).filter(|&i| s.parts[i] == part && kept.nearest(&s.points, s.points[i], 1.0).is_none()).count()
}

fn frames() -> Vec<(Quat, Vec3)> {
    [(0.0, 0.0, 0.0), (2.4, 0.3, -1.1), (-0.8, 1.2, 2.9), (3.1, -0.6, 0.4), (1.5, 2.2, -2.0), (-2.7, -1.4, 1.0)]
        .iter()
        .map(|&(x, y, z)| (Quat::from_euler(glam::EulerRot::XYZ, x, y, z), Vec3::new(70.0 * x, -40.0 * y, 90.0 * z)))
        .collect()
}

#[test]
fn a_thin_perforated_plate_stays_whole_wherever_a_block_stands() {
    for gap in [4.0, 6.0, 10.0] {
        for (r, t) in frames() {
            let s = perforated(Some(gap)).transformed(r, t);
            let c = check(&s, None);
            assert!(s.kept(&c.segmentation, Part::Object) >= 0.99, "gap {gap}: plate kept {}", s.kept(&c.segmentation, Part::Object));
            assert_eq!(lost(&s, &c.segmentation, Part::Object), 0, "gap {gap}");
            assert_eq!(s.kept(&c.segmentation, Part::Marker), 0.0, "gap {gap}: the block");
            assert!(s.kept(&c.segmentation, Part::Table) <= 0.02, "gap {gap}: table kept {}", s.kept(&c.segmentation, Part::Table));
            assert_eq!(c.unsure, None, "gap {gap}");
            // Alignment uses the table: the real one, facing the part.
            let support = c.segmentation.support.expect("the table");
            assert!(support.normal.dot(r * Vec3::Z) > 0.999 && support.height_of(t).abs() < 0.05, "{support:?}");
        }
    }
}

#[test]
fn table_seen_through_holes_stays_out() {
    let s = perforated(None);
    let c = check(&s, None);
    let in_holes = |i: &usize| s.parts[*i] == Part::Table && s.points[*i].x.abs() < 44.0 && s.points[*i].y.abs() < 29.0;
    let all = (0..s.points.len()).filter(in_holes).count();
    let kept = (0..s.points.len()).filter(in_holes).filter(|&i| c.segmentation.labels[i] == SegmentLabel::Object).count();
    assert!(all > 400 && kept == 0, "{kept} of {all} table points in the holes kept");
    // Little table in view and nothing else on it: cut, and it says so.
    assert!(s.kept(&c.segmentation, Part::Object) >= 0.99);
    assert_eq!(c.unsure, Some(Unsure::BareTable));
}

/// A disc (or flange) of radius 70 with its top at z = `h`, a 50 x 30 x 8 mm block (or hub) on it,
/// over a desk at z = 0 seen `desk` mm beyond it; its side wall seen or not.
fn on_disc(h: f32, desk: f32, wall: bool) -> Scene {
    let mut b = Build::new(5);
    let r = 70.0;
    let under = |q: Vec2| q.x.abs() <= 25.0 && q.y.abs() <= 15.0;
    let out = r + desk;
    b.level(Part::Board, h, [-r, r], [-r, r], 1.0, |q| q.length() <= r && !under(q));
    b.block(Part::Object, [-25.0, 25.0], [-15.0, 15.0], [h + 0.05, h + 8.0]);
    if wall {
        b.round(Part::Board, Vec2::ZERO, r, [0.05, h], 1.0);
    }
    if desk > 0.0 {
        b.level(Part::Table, 0.0, [-out, out], [-out, out], 1.0, |q| (r + 0.7..=out).contains(&q.length()));
    }
    b.s
}

#[test]
fn a_disc_over_a_desk_is_kept_with_the_note_and_the_desk_goes() {
    // The same points are a part on a turntable and a flange with a hub.
    for (h, desk) in [(12.0, 60.0), (25.0, 50.0), (42.0, 60.0)] {
        for wall in [true, false] {
            for (r, t) in frames().into_iter().take(3) {
                let s = on_disc(h, desk, wall).transformed(r, t);
                let c = check(&s, None);
                assert_eq!(c.unsure, Some(Unsure::RaisedPlate), "h {h} wall {wall}");
                assert!(s.kept(&c.segmentation, Part::Object) == 1.0 && s.kept(&c.segmentation, Part::Board) >= 0.99, "h {h} wall {wall}");
                assert!(s.kept(&c.segmentation, Part::Table) <= 0.02, "h {h} wall {wall}: desk kept {}", s.kept(&c.segmentation, Part::Table));
                assert!(c.segmentation.support.is_some_and(|p| p.height_of(t).abs() < 0.1), "the desk is the table: {:?}", c.segmentation.support);
            }
        }
    }
}

#[test]
fn a_disc_larger_than_the_desk_in_view_is_never_cut() {
    // `find_table` takes the disc's top for the table here; the narrow desk beside it says no.
    for desk in [3.0, 8.0, 15.0] {
        for wall in [true, false] {
            for (r, t) in frames().into_iter().take(3) {
                let s = on_disc(25.0, desk, wall).transformed(r, t);
                let c = check(&s, None);
                assert!(s.kept(&c.segmentation, Part::Object) == 1.0 && s.kept(&c.segmentation, Part::Board) >= 0.99, "desk {desk} wall {wall}: disc kept {}", s.kept(&c.segmentation, Part::Board));
                assert_eq!(c.unsure, Some(Unsure::RaisedPlate), "desk {desk} wall {wall}");
            }
        }
    }
    // Only a corner of the desk in view (one side, 12 mm wide): too little to be sure of it, so the
    // pass stays whole and says why.
    let mut s = on_disc(25.0, 12.0, false);
    let keep: Vec<bool> = s.points.iter().zip(&s.parts).map(|(p, q)| *q != Part::Table || (p.x > 50.0 && p.y > 20.0)).collect();
    let mut k = keep.iter();
    s.points.retain(|_| *k.next().unwrap());
    let mut k = keep.iter();
    s.normals.retain(|_| *k.next().unwrap());
    let mut k = keep.iter();
    s.parts.retain(|_| *k.next().unwrap());
    let c = check(&s, None);
    assert_eq!((c.unsure, c.segmentation.count(SegmentLabel::Object)), (Some(Unsure::RaisedPlate), s.points.len()));
    assert!(c.segmentation.support.is_none(), "no table is claimed");
    assert!(!whole_by_default(c.unsure, 10, 100), "the note is no doubt about the table");
}

#[test]
fn a_refused_table_keeps_the_pass_whole_and_says_so_and_a_clean_plate_does_not() {
    // A cloth with 0.9 mm waves: not flat, so not cut, but it reaches far beyond the part all
    // round and shows no side of its own.
    let mut b = Build::new(3);
    let wave = |q: Vec2| 0.9 * (q.x / 6.0).sin();
    let mut flat = Build::new(3);
    flat.level(Part::Table, 0.0, [-100.0, 100.0], [-100.0, 100.0], 1.0, |q| q.x.abs() > 15.0 || q.y.abs() > 15.0);
    for (p, n) in flat.s.points.iter().zip(&flat.s.normals) {
        b.s.add(Part::Table, *p + Vec3::Z * wave(p.truncate()), *n);
    }
    b.block(Part::Object, [-15.0, 15.0], [-15.0, 15.0], [0.0, 25.0]);
    let c = check(&b.s, None);
    assert_eq!(c.segmentation.count(SegmentLabel::Object), b.s.points.len(), "nothing is cut");
    assert_eq!(c.unsure, Some(Unsure::OnlyThePlane));
    assert!(c.segmentation.support.is_none());
    // The same block and table, flat: a table.
    flat.block(Part::Object, [-15.0, 15.0], [-15.0, 15.0], [0.0, 25.0]);
    let c = check(&flat.s, None);
    assert!(c.unsure.is_none() && c.segmentation.support.is_some() && flat.s.kept(&c.segmentation, Part::Table) < 0.02);
    // Clean plates, their sides in view: the plain one, the perforated one, one with a boss.
    let only_part = |s: Scene| {
        let mut out = Scene::default();
        for i in (0..s.points.len()).filter(|&i| s.parts[i] == Part::Object) {
            out.add(Part::Object, s.points[i], s.normals[i]);
        }
        out
    };
    let mut boss = Build::new(9);
    boss.block(Part::Object, [-40.0, 40.0], [-30.0, 30.0], [0.0, 3.0]);
    boss.block(Part::Object, [5.0, 17.0], [-6.0, 6.0], [3.0, 12.0]);
    for (name, s) in [("perforated", only_part(perforated(None))), ("one boss", boss.s)] {
        let c = check(&s, None);
        let kept = c.segmentation.count(SegmentLabel::Object);
        // A thin sheet alone is no object to tell apart (0 kept): the app then shows the whole pass.
        assert!(c.unsure.is_none() && (kept == s.points.len() || kept == 0), "{name}: {:?}, {kept} of {} kept", c.unsure, s.points.len());
    }
}

#[test]
fn a_part_cropped_without_its_table_is_kept_whole() {
    // Like the ice scraper's cropped scan: a flat body with a raised middle part, its side seen on
    // about half of the outline. Plane Cut (with an up hint) takes the body's face for a table.
    let mut b = Build::new(21);
    let middle = |q: Vec2| q.x.abs() <= 50.0 && q.y.abs() <= 13.0;
    b.level(Part::Object, 0.0, [-66.0, 66.0], [-22.0, 22.0], 1.0, |q| !middle(q));
    b.level(Part::Object, 5.0, [-50.0, 50.0], [-13.0, 13.0], 1.0, |_| true);
    b.sides(Part::Object, [-50.0, 50.0], [-13.0, 13.0], [0.0, 5.0]);
    for i in 0..=188 {
        for h in 0..=5 {
            b.add(Part::Object, Vec3::new(-66.0 + 0.7 * i as f32, -22.0, -0.7 * h as f32), -Vec3::Y);
        }
    }
    let s = b.s;
    assert!(find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(Vec3::Z)).is_some(), "find_table alone is no proof of a table");
    for (r, t) in frames() {
        let s = Scene { points: s.points.clone(), normals: s.normals.clone(), parts: s.parts.clone() }.transformed(r, t);
        let c = check(&s, None);
        assert!(s.kept(&c.segmentation, Part::Object) >= 0.99, "scraper kept {}", s.kept(&c.segmentation, Part::Object));
    }
    // A ball on its own base plate, the plate's side in view all round.
    let mut b = Build::new(22);
    b.level(Part::Object, 4.0, [-30.0, 30.0], [-30.0, 30.0], 1.0, |q| q.length() > 6.0);
    b.sides(Part::Object, [-30.0, 30.0], [-30.0, 30.0], [0.0, 4.0]);
    for i in 0..60 {
        let polar = (i as f32 + 0.5) / 60.0 * 2.7;
        let n = (std::f32::consts::TAU * 15.0 * polar.sin() / STEP).ceil() as i32;
        for k in 0..n {
            let a = Vec2::from_angle(k as f32 / n as f32 * std::f32::consts::TAU) * polar.sin();
            let d = a.extend(polar.cos());
            b.add(Part::Object, Vec3::new(0.0, 0.0, 18.5) + d * 15.0, d);
        }
    }
    let c = check(&b.s, None);
    assert_eq!(c.segmentation.count(SegmentLabel::Object), b.s.points.len(), "ball and base plate");
}

#[test]
fn an_exclude_click_on_the_disc_keeps_the_part_alone() {
    for desk in [60.0, 8.0] {
        for wall in [true, false] {
            for (r, t) in frames().into_iter().take(3) {
                let s = on_disc(25.0, desk, wall).transformed(r, t);
                let click = |p: Vec3| r * p + t;
                let seeds = Seeds { positive: Vec::new(), negative: vec![click(Vec3::new(50.0, 10.0, 25.0))] };
                let c = check(&s, Some(&seeds));
                assert!(s.kept(&c.segmentation, Part::Object) >= 0.99, "desk {desk} wall {wall}: part kept {}", s.kept(&c.segmentation, Part::Object));
                assert!(s.kept(&c.segmentation, Part::Board) <= 0.02, "desk {desk} wall {wall}: disc kept {}", s.kept(&c.segmentation, Part::Board));
                assert_eq!(s.kept(&c.segmentation, Part::Table), 0.0);
                assert!(c.segmentation.support.is_some_and(|p| p.height_of(click(Vec3::new(50.0, 10.0, 25.0))).abs() < 0.1), "the disc is the table now");
                // With a keep click on the part as well: the same.
                let both = Seeds { positive: vec![click(Vec3::new(0.0, 0.0, 33.0))], ..seeds };
                assert_eq!(check(&s, Some(&both)).segmentation.count(SegmentLabel::Object), c.segmentation.count(SegmentLabel::Object));
            }
        }
    }
}

#[test]
fn clicks_start_from_the_clear_table() {
    // An exclude click on the block beside the thin plate: without the shared table the older
    // route came back and dropped half of the plate.
    let s = perforated(Some(6.0));
    let on_block = Vec3::new(60.0, -12.0, 12.0);
    let c = check(&s, Some(&Seeds { positive: Vec::new(), negative: vec![on_block] }));
    assert!(s.kept(&c.segmentation, Part::Object) >= 0.99 && lost(&s, &c.segmentation, Part::Object) == 0, "plate kept {}", s.kept(&c.segmentation, Part::Object));
    assert_eq!(s.kept(&c.segmentation, Part::Marker), 0.0);
    // An exclude click on the table right beside the plate means the table, not the plate.
    let c = check(&s, Some(&Seeds { positive: Vec::new(), negative: vec![Vec3::new(0.0, -31.4, 0.0)] }));
    assert!(s.kept(&c.segmentation, Part::Object) >= 0.99, "plate kept {}", s.kept(&c.segmentation, Part::Object));
    // A keep click on the block takes the block; one on the plate's lowest row takes the plate.
    let c = check(&s, Some(&Seeds { positive: vec![on_block], negative: Vec::new() }));
    assert!(s.kept(&c.segmentation, Part::Marker) >= 0.99 && s.kept(&c.segmentation, Part::Object) <= 0.01);
    let c = check(&s, Some(&Seeds { positive: vec![Vec3::new(0.0, -30.0, 0.1)], negative: Vec::new() }));
    assert!(s.kept(&c.segmentation, Part::Object) >= 0.99 && s.kept(&c.segmentation, Part::Marker) == 0.0);
}

#[test]
fn two_equal_parts_are_both_kept_as_a_close_call() {
    let mut b = Build::new(8);
    let parts = [[-50.0, -10.0], [10.0, 50.0]];
    b.level(Part::Table, 0.0, [-80.0, 80.0], [-60.0, 60.0], 1.0, |q| !(q.y.abs() <= 20.0 && parts.iter().any(|x| (x[0]..=x[1]).contains(&q.x))));
    b.block(Part::Object, parts[0], [-20.0, 20.0], [0.05, 12.0]);
    b.block(Part::Clutter, parts[1], [-20.0, 20.0], [0.05, 12.0]);
    b.block(Part::Marker, [60.0, 72.0], [30.0, 42.0], [0.05, 10.0]);
    let c = check(&b.s, None);
    assert_eq!(c.unsure, Some(Unsure::CloseCall));
    for part in [Part::Object, Part::Clutter] {
        assert!(b.s.kept(&c.segmentation, part) >= 0.99, "{part:?} kept {}", b.s.kept(&c.segmentation, part));
    }
    assert_eq!(b.s.kept(&c.segmentation, Part::Marker), 0.0);
}

/// Three objects of different size on a table (the simulator's desk scene, scanned by hand): none is
/// clearly the part, and the other passes of the project hold all three.
#[test]
fn solid_objects_of_similar_size_are_all_kept_and_one_click_drops_one() {
    let mut b = Build::new(9);
    let size = [([-50.0, -10.0], 40.0), ([2.0, 32.0], 28.0), ([44.0, 66.0], 20.0)];
    b.level(Part::Table, 0.0, [-90.0, 90.0], [-60.0, 60.0], 1.0, |q| !(q.y.abs() <= 15.0 && size.iter().any(|(x, _)| (x[0]..=x[1]).contains(&q.x))));
    for ((x, h), part) in size.into_iter().zip([Part::Object, Part::Clutter, Part::Clutter]) {
        b.block(part, x, [-15.0, 15.0], [0.05, h]);
    }
    b.block(Part::Marker, [60.0, 72.0], [30.0, 42.0], [0.05, 10.0]);
    let c = check(&b.s, None);
    assert_eq!(c.unsure, Some(Unsure::CloseCall));
    for part in [Part::Object, Part::Clutter] {
        assert!(b.s.kept(&c.segmentation, part) >= 0.99, "{part:?} kept {}", b.s.kept(&c.segmentation, part));
    }
    assert_eq!((b.s.kept(&c.segmentation, Part::Marker), b.s.kept(&c.segmentation, Part::Table)), (0.0, 0.0));
    let c = check(&b.s, Some(&Seeds { positive: Vec::new(), negative: vec![Vec3::new(55.0, 0.0, 20.0)] }));
    assert_eq!(b.s.kept(&c.segmentation, Part::Object), 1.0);
    let clutter = |x: f32| (0..b.s.points.len()).filter(|&i| b.s.parts[i] == Part::Clutter && (b.s.points[i].x > 40.0) == (x > 40.0) && c.segmentation.labels[i] == SegmentLabel::Object).count();
    assert!(clutter(20.0) > 1000 && clutter(55.0) == 0, "{} / {}", clutter(20.0), clutter(55.0));
}

#[test]
fn the_lowest_rows_and_an_underside_come_back_and_the_table_beside_them_does_not() {
    // A box whose walls reach the table, its underside seen in another view (a merged scan).
    let mut b = Build::new(13);
    b.level(Part::Table, 0.0, [-60.0, 60.0], [-60.0, 60.0], 1.0, |q| q.x.abs() > 20.3 || q.y.abs() > 15.3);
    b.block(Part::Object, [-20.0, 20.0], [-15.0, 15.0], [0.0, 20.0]);
    b.level(Part::Base, 0.0, [-20.0, 20.0], [-15.0, 15.0], -1.0, |_| true);
    let c = check(&b.s, None);
    let (mut low, mut kept) = (0, 0);
    for i in (0..b.s.points.len()).filter(|&i| b.s.parts[i] == Part::Object && b.s.points[i].z < 0.5) {
        low += 1;
        kept += (c.segmentation.labels[i] == SegmentLabel::Object) as usize;
    }
    assert!(low > 150 && kept == low, "{kept} of {low} points of the lowest rows");
    assert!(b.s.kept(&c.segmentation, Part::Base) >= 0.99, "underside kept {}", b.s.kept(&c.segmentation, Part::Base));
    assert_eq!(b.s.kept(&c.segmentation, Part::Table), 0.0, "table right beside the walls");
    // A scanner's normals lean over at the foot of a wall: such table points stay out unless they
    // lie above the table's plane and so could be the wall (all of them came back at first, and Make
    // Solid closed a bubble inside the part on three scenes).
    let mut leaning = b.s;
    let mut foot = Vec::new();
    for i in 0..leaning.points.len() {
        let p = leaning.points[i];
        if leaning.parts[i] == Part::Table && p.x.abs() < 21.4 && p.y.abs() < 16.4 {
            let out = if p.x.abs() - 20.0 > p.y.abs() - 15.0 { Vec3::X * p.x.signum() } else { Vec3::Y * p.y.signum() };
            leaning.normals[i] = (out + Vec3::Z * 0.4).normalize();
            foot.push(i);
        }
    }
    let c = check(&leaning, None);
    assert_eq!(leaning.kept(&c.segmentation, Part::Object), 1.0);
    let back = |low: bool| foot.iter().filter(|&&i| (leaning.points[i].z < -0.02) == low && c.segmentation.labels[i] == SegmentLabel::Object).count();
    assert!(foot.len() > 100 && back(true) == 0 && 2 * back(false) < foot.len(), "{} + {} of {} table points at the foot", back(true), back(false), foot.len());
    // Without normals the rows clear of the table's noise still come back.
    let mut b = Build::new(14);
    b.level(Part::Table, 0.0, [-60.0, 60.0], [-60.0, 60.0], 1.0, |q| q.x.abs() > 20.3 || q.y.abs() > 15.3);
    b.block(Part::Object, [-20.0, 20.0], [-15.0, 15.0], [0.3, 20.0]);
    let c = segment_object_checked(&b.s.points, None, &SegmentConfig::default(), None, None);
    assert!(b.s.kept(&c.segmentation, Part::Object) == 1.0 && b.s.kept(&c.segmentation, Part::Table) <= 0.001, "kept {}, table {}", b.s.kept(&c.segmentation, Part::Object), b.s.kept(&c.segmentation, Part::Table));
}

#[test]
fn the_piece_search_links_exactly_the_points_closer_than_the_link() {
    // Against the definition, on random points (the grid search takes shortcuts).
    let mut rng = Lcg(77);
    let points: Vec<Vec3> = (0..900).map(|_| Vec3::new(rng.next(), rng.next(), rng.next()) * 9.0).collect();
    let subset: Vec<usize> = (0..points.len()).filter(|i| i % 7 != 0).collect();
    for link in [0.8f32, 1.5, 2.1] {
        let (label, sizes) = linked_pieces(&points, &subset, link);
        let mut piece: Vec<usize> = (0..subset.len()).collect();
        loop {
            let mut changed = false;
            for a in 0..subset.len() {
                for b in 0..a {
                    if points[subset[a]].distance_squared(points[subset[b]]) < link * link && piece[a] != piece[b] {
                        let m = piece[a].min(piece[b]);
                        (piece[a], piece[b]) = (m, m);
                        changed = true;
                    }
                }
            }
            if !changed {
                break;
            }
        }
        let mut order: Vec<usize> = Vec::new();
        for (k, p) in piece.iter().enumerate() {
            let id = order.iter().position(|o| o == p).unwrap_or_else(|| {
                order.push(*p);
                order.len() - 1
            });
            assert_eq!(label[k], id, "link {link}, point {k}");
        }
        assert_eq!(sizes.len(), order.len());
        assert_eq!(sizes.iter().sum::<usize>(), subset.len());
    }
}

#[test]
fn a_curved_part_alone_is_not_cut_along_a_chord() {
    // Half of a cylinder seen from above: its largest "plane" is a chord or tangent band, with the
    // two flanks or the crown to one side.
    for r in [18.0, 30.0, 45.0] {
        let mut b = Build::new(31);
        for k in 0..(2.6 * r / STEP) as i32 {
            let a = -1.3 + k as f32 * STEP / r;
            let n = Vec3::new(a.sin(), 0.0, a.cos());
            for j in 0..=(100.0 / STEP) as i32 {
                b.add(Part::Object, Vec3::new(0.0, j as f32 * STEP - 50.0, 0.0) + n * r, n);
            }
        }
        for (q, t) in frames() {
            let s = Scene { points: b.s.points.clone(), normals: b.s.normals.clone(), parts: b.s.parts.clone() }.transformed(q, t);
            let c = check(&s, None);
            assert!(c.unsure.is_none() && s.kept(&c.segmentation, Part::Object) == 1.0, "r {r}: {:?} {:?}, kept {}", c.unsure, c.plane, s.kept(&c.segmentation, Part::Object));
            // Without normals too.
            let c = segment_object_checked(&s.points, None, &SegmentConfig::default(), None, None);
            assert_eq!(s.kept(&c.segmentation, Part::Object), 1.0, "r {r}, no normals: {:?}", c.plane);
        }
    }
}

/// A 90 x 70 mm tray on a table: its floor 12 mm up, a 3 mm wall round it to 24 mm.
fn tray() -> Scene {
    let mut b = Build::new(33);
    let out = |q: Vec2| q.x.abs() > 45.0 || q.y.abs() > 35.0;
    b.level(Part::Table, 0.0, [-80.0, 80.0], [-70.0, 70.0], 1.0, out);
    b.level(Part::Object, 12.0, [-42.0, 42.0], [-32.0, 32.0], 1.0, |_| true);
    b.level(Part::Object, 24.0, [-45.0, 45.0], [-35.0, 35.0], 1.0, |q| q.x.abs() > 42.0 || q.y.abs() > 32.0);
    b.sides(Part::Object, [-45.0, 45.0], [-35.0, 35.0], [0.05, 24.0]);
    b.sides(Part::Object, [-42.0, 42.0], [-32.0, 32.0], [12.0, 24.0]);
    b.s
}

#[test]
fn the_floor_of_a_tray_and_a_curved_top_are_no_raised_plate() {
    let s = tray();
    let c = check(&s, None);
    assert!(c.unsure.is_none() && s.kept(&c.segmentation, Part::Object) >= 0.99 && s.kept(&c.segmentation, Part::Table) <= 0.02, "tray: {:?}", c.unsure);
    // A lid: a shallow dome (radius 160 over 100 mm) with a knob.
    let mut b = Build::new(34);
    let top = |q: Vec2| 22.0 - q.length_squared() / 320.0;
    b.level(Part::Table, 0.0, [-110.0, 110.0], [-110.0, 110.0], 1.0, |q| q.length() > 50.5);
    let mut flat = Build::new(34);
    flat.level(Part::Object, 0.0, [-50.0, 50.0], [-50.0, 50.0], 1.0, |q| q.length() <= 50.0 && q.length() > 8.0);
    for p in flat.s.points {
        let q = p.truncate();
        b.add(Part::Object, q.extend(top(q) + p.z), (q / 160.0).extend(1.0).normalize());
    }
    b.round(Part::Object, Vec2::ZERO, 50.0, [0.05, top(Vec2::X * 50.0)], 1.0);
    b.round(Part::Object, Vec2::ZERO, 8.0, [21.0, 32.0], 1.0);
    b.level(Part::Object, 32.0, [-8.0, 8.0], [-8.0, 8.0], 1.0, |q| q.length() <= 8.0);
    let c = check(&b.s, None);
    assert!(c.unsure.is_none() && b.s.kept(&c.segmentation, Part::Object) >= 0.99 && b.s.kept(&c.segmentation, Part::Table) <= 0.02, "lid: {:?}", c.unsure);
}

#[test]
fn a_thin_plate_that_hides_most_of_the_table_is_not_taken_for_it() {
    // 1.2 mm thick, larger than the table in view, with two bosses: its top is the largest plane,
    // and the real table lies nearer under it than any search for a lower surface looks.
    for (t, margin, side) in [(1.0, 12.0, true), (1.2, 12.0, true), (1.2, 25.0, true), (1.4, 18.0, true), (1.2, 12.0, false), (1.4, 18.0, false)] {
        let mut b = Build::new(41);
        let bosses = [Vec2::new(-20.0, 8.0), Vec2::new(24.0, -12.0)];
        let (hx, hy) = (60.0f32, 50.0f32);
        b.level(Part::Table, 0.0, [-hx - margin, hx + margin], [-hy - margin, hy + margin], 1.0, |q| q.x.abs() > hx || q.y.abs() > hy);
        b.level(Part::Object, t, [-hx, hx], [-hy, hy], 1.0, |q| bosses.iter().all(|c| c.distance(q) > 6.0));
        if side {
            b.sides(Part::Object, [-hx, hx], [-hy, hy], [0.05, t]);
        }
        for c in bosses {
            b.round(Part::Object, c, 6.0, [t, 10.0], 1.0);
            b.level(Part::Object, 10.0, [c.x - 6.0, c.x + 6.0], [c.y - 6.0, c.y + 6.0], 1.0, |q| c.distance(q) <= 6.0);
        }
        for (r, m) in frames().into_iter().take(3) {
            let s = Scene { points: b.s.points.clone(), normals: b.s.normals.clone(), parts: b.s.parts.clone() }.transformed(r, m);
            let c = check(&s, None);
            assert!(s.kept(&c.segmentation, Part::Object) >= 0.99, "{t} mm, table {margin} mm round it, side {side}: kept {} ({:?}, {:?})", s.kept(&c.segmentation, Part::Object), c.unsure, c.plane);
        }
    }
}

#[test]
fn a_thin_plate_with_bosses_alone_is_kept_whole() {
    // Its sides are lower than the older route's band of 1.5 mm: that one took the plate for a
    // table and kept the bosses (random scene 25).
    for t in [1.0, 1.2, 2.0] {
        let mut b = Build::new(43);
        b.block(Part::Object, [-50.0, 50.0], [-25.0, 25.0], [0.0, t]);
        b.block(Part::Object, [-30.0, -18.0], [-10.0, 4.0], [t, 12.0]);
        b.block(Part::Object, [15.0, 25.0], [-4.0, 8.0], [t, 9.0]);
        for (q, m) in frames() {
            let s = Scene { points: b.s.points.clone(), normals: b.s.normals.clone(), parts: b.s.parts.clone() }.transformed(q, m);
            let c = check(&s, None);
            assert_eq!((c.segmentation.count(SegmentLabel::Object), c.unsure), (s.points.len(), None), "{t} mm: {:?}", c.plane);
        }
        // A loose clump beside it, excluded with a click (and the plate kept with one): only that goes.
        b.block(Part::Clutter, [70.0, 80.0], [-5.0, 5.0], [0.0, 10.0]);
        let clump = vec![Vec3::new(75.0, 0.0, 10.0)];
        for keep in [Vec::new(), vec![Vec3::new(0.0, 15.0, t)]] {
            let c = check(&b.s, Some(&Seeds { positive: keep, negative: clump.clone() }));
            assert!(b.s.kept(&c.segmentation, Part::Object) == 1.0 && b.s.kept(&c.segmentation, Part::Clutter) == 0.0, "{t} mm: plate kept {}", b.s.kept(&c.segmentation, Part::Object));
        }
        // Excluding the plate itself still takes it for the table: the bosses stay.
        let c = check(&b.s, Some(&Seeds { positive: Vec::new(), negative: vec![Vec3::new(0.0, 15.0, t)] }));
        assert!(b.s.kept(&c.segmentation, Part::Object) < 0.5, "{t} mm");
    }
}

/// The points `keep` says.
fn only(s: &Scene, keep: impl Fn(usize) -> bool) -> Scene {
    let mut out = Scene::default();
    for i in (0..s.points.len()).filter(|&i| keep(i)) {
        out.add(s.parts[i], s.points[i], s.normals[i]);
    }
    out
}

#[test]
fn a_part_crossed_by_an_unseen_strip_stays_whole() {
    // Both sides stand on the table; the smaller one was taken for another object and lost.
    for gap in [2.5, 4.0, 8.0] {
        for (r, t) in frames().into_iter().take(3) {
            let whole = perforated(Some(6.0));
            let s = only(&whole, |i| (whole.points[i].x + 20.0).abs() > 0.5 * gap).transformed(r, t);
            let c = check(&s, None);
            assert!(s.kept(&c.segmentation, Part::Object) >= 0.99, "gap {gap}: plate kept {}", s.kept(&c.segmentation, Part::Object));
            assert_eq!((s.kept(&c.segmentation, Part::Marker), c.unsure), (0.0, None), "gap {gap}");
            // A keep click on the smaller side takes both as well; an exclude click drops that side.
            let click = r * Vec3::new(-38.0, 3.5, 2.0) + t;
            let c = check(&s, Some(&Seeds { positive: vec![click], negative: Vec::new() }));
            assert!(s.kept(&c.segmentation, Part::Object) >= 0.99, "gap {gap}: with a keep click {}", s.kept(&c.segmentation, Part::Object));
            let c = check(&s, Some(&Seeds { positive: Vec::new(), negative: vec![click] }));
            assert!((0.5..0.9).contains(&s.kept(&c.segmentation, Part::Object)), "gap {gap}: with an exclude click {}", s.kept(&c.segmentation, Part::Object));
        }
    }
    // Without a table, and across a cylinder of 15 mm radius, whose surface bends on.
    let mut b = Build::new(51);
    for k in 0..(3.0 * 15.0 / STEP) as i32 {
        let a = -1.5 + k as f32 * STEP / 15.0;
        let n = Vec3::new(a.sin(), 0.0, a.cos());
        for j in 0..=(80.0 / STEP) as i32 {
            b.add(Part::Object, Vec3::new(0.0, j as f32 * STEP - 40.0, 0.0) + n * 15.0, n);
        }
    }
    let s = only(&b.s, |i| (b.s.points[i].x - 5.0).abs() > 4.0);
    assert_eq!(s.kept(&check(&s, None).segmentation, Part::Object), 1.0, "cylinder");
}

/// A 100 x 60 x 3 mm plate with a boss (radius `r`, 15 mm up) and no table; its side seen in front or not.
fn bossed_plate(r: f32, front: bool) -> Scene {
    let mut b = Build::new(52);
    let c = Vec2::new(10.0, 5.0);
    b.level(Part::Object, 3.0, [-50.0, 50.0], [-30.0, 30.0], 1.0, |q| c.distance(q) > r);
    b.round(Part::Object, c, r, [3.0, 15.0], 1.0);
    b.level(Part::Object, 15.0, [c.x - r, c.x + r], [c.y - r, c.y + r], 1.0, |q| c.distance(q) <= r);
    if front {
        for i in 0..=142 {
            for h in 0..4 {
                b.add(Part::Object, Vec3::new(-50.0 + STEP * i as f32, -30.0, STEP * h as f32), -Vec3::Y);
            }
        }
    }
    b.s
}

#[test]
fn a_plate_with_a_boss_seen_without_its_side_is_not_cut_silently() {
    // Its face is level and seen all round the boss, as a table is: 5 % of the part was kept.
    for front in [false, true] {
        for (r, t) in frames() {
            let s = bossed_plate(6.0, front).transformed(r, t);
            let c = check(&s, None);
            assert_eq!((c.segmentation.count(SegmentLabel::Object), c.unsure), (s.points.len(), Some(Unsure::OnlyThePlane)), "side seen {front}");
            assert!(c.segmentation.support.is_none());
            // When it was a table: one click on it leaves what stands on it.
            let c = check(&s, Some(&Seeds { positive: Vec::new(), negative: vec![r * Vec3::new(-30.0, 0.0, 3.0) + t] }));
            let kept = c.segmentation.count(SegmentLabel::Object);
            assert!(kept > 500 && 5 * kept < s.points.len(), "{kept} of {}", s.points.len());
        }
    }
    // A wider boss (over a fifth of the points) looks like a part on a little table: cut, and noted.
    let c = check(&bossed_plate(16.0, false), None);
    assert_eq!(c.unsure, Some(Unsure::BareTable));
    assert!(!whole_by_default(c.unsure, 30, 100));
}

#[test]
fn a_click_on_the_side_of_a_plate_removes_the_plate_not_the_part() {
    for desk in [60.0, 8.0] {
        for (r, t) in frames().into_iter().take(3) {
            let s = on_disc(25.0, desk, true).transformed(r, t);
            for a in [0.3f32, 2.0, 4.4] {
                let click = r * (Vec2::from_angle(a) * 70.0).extend(12.0) + t;
                let c = check(&s, Some(&Seeds { positive: Vec::new(), negative: vec![click] }));
                assert!(s.kept(&c.segmentation, Part::Object) >= 0.99, "desk {desk}: part kept {}", s.kept(&c.segmentation, Part::Object));
                assert!(s.kept(&c.segmentation, Part::Board) <= 0.02, "desk {desk}: disc kept {}", s.kept(&c.segmentation, Part::Board));
            }
        }
    }
}

#[test]
fn a_click_on_the_side_takes_the_lowest_plate_not_the_largest_face() {
    // A 120 x 90 mm plate with a boss on a smaller disc: the plate's top is the largest face.
    for thick in [1.3, 6.0] {
        let mut b = Build::new(56);
        let on_part = |q: Vec2| (-20.0..=100.0).contains(&q.x) && q.y.abs() <= 45.0;
        let (r, h, boss) = (60.0, 20.0, Vec2::new(40.0, 10.0));
        b.level(Part::Board, h, [-r, r], [-r, r], 1.0, |q| q.length() <= r && !on_part(q));
        b.round(Part::Board, Vec2::ZERO, r, [0.05, h], 1.0);
        b.level(Part::Table, 0.0, [-110.0, 140.0], [-110.0, 110.0], 1.0, |q| q.length() > r + 0.7 && !on_part(q));
        b.level(Part::Object, h + thick, [-20.0, 100.0], [-45.0, 45.0], 1.0, |q| q.distance(boss) > 9.0);
        b.sides(Part::Object, [-20.0, 100.0], [-45.0, 45.0], [h + 0.05, h + thick]);
        b.round(Part::Object, boss, 9.0, [h + thick, h + 20.0], 1.0);
        b.level(Part::Object, h + 20.0, [31.0, 49.0], [1.0, 19.0], 1.0, |q| q.distance(boss) <= 9.0);
        assert_eq!(check(&b.s, None).unsure, Some(Unsure::RaisedPlate), "{thick} mm");
        for click in [Vec3::new(-60.0, 0.0, 12.0), Vec3::new(0.0, -60.0, 19.7), Vec3::new(-45.0, 0.0, h)] {
            let c = check(&b.s, Some(&Seeds { positive: Vec::new(), negative: vec![click] }));
            assert!(b.s.kept(&c.segmentation, Part::Object) >= 0.99, "{thick} mm, click {click}: part kept {}", b.s.kept(&c.segmentation, Part::Object));
            assert!(b.s.kept(&c.segmentation, Part::Board) <= 0.02, "{thick} mm, click {click}: disc kept {}", b.s.kept(&c.segmentation, Part::Board));
        }
    }
}

#[test]
fn a_low_board_is_named_and_one_click_removes_it() {
    for h in [3.5, 5.0, 8.0] {
        let s = on_disc(h, 40.0, true);
        let c = check(&s, None);
        assert_eq!(c.unsure, Some(Unsure::RaisedPlate), "{h} mm");
        assert!(s.kept(&c.segmentation, Part::Object) == 1.0 && s.kept(&c.segmentation, Part::Board) >= 0.99 && s.kept(&c.segmentation, Part::Table) <= 0.02, "{h} mm");
        for click in [Vec3::new(50.0, 10.0, h), Vec3::new(70.0, 0.0, 0.5 * h)] {
            let c = check(&s, Some(&Seeds { positive: Vec::new(), negative: vec![click] }));
            assert!(s.kept(&c.segmentation, Part::Object) >= 0.99 && s.kept(&c.segmentation, Part::Board) <= 0.02, "{h} mm, click {click}: part {}, board {}", s.kept(&c.segmentation, Part::Object), s.kept(&c.segmentation, Part::Board));
        }
    }
    // A thin plate with two small bosses on a table is a part, not a board.
    let mut b = Build::new(53);
    b.level(Part::Table, 0.0, [-110.0, 110.0], [-90.0, 90.0], 1.0, |q| q.x.abs() > 50.5 || q.y.abs() > 30.5);
    let bosses = [Vec2::new(-20.0, 8.0), Vec2::new(24.0, -12.0)];
    b.level(Part::Object, 5.0, [-50.0, 50.0], [-30.0, 30.0], 1.0, |q| bosses.iter().all(|c| c.distance(q) > 6.0));
    b.sides(Part::Object, [-50.0, 50.0], [-30.0, 30.0], [0.05, 5.0]);
    for c in bosses {
        b.round(Part::Object, c, 6.0, [5.0, 14.0], 1.0);
        b.level(Part::Object, 14.0, [c.x - 6.0, c.x + 6.0], [c.y - 6.0, c.y + 6.0], 1.0, |q| c.distance(q) <= 6.0);
    }
    let c = check(&b.s, None);
    assert!(c.unsure.is_none() && b.s.kept(&c.segmentation, Part::Object) >= 0.99, "{:?}", c.unsure);
}

#[test]
fn a_table_that_stays_in_the_pass_is_named() {
    // A turntable without the desk: its side in view, and not.
    for (wall, why) in [(true, Unsure::RaisedPlate), (false, Unsure::OnlyThePlane)] {
        let s = on_disc(25.0, 0.0, wall);
        let c = check(&s, None);
        assert_eq!((c.segmentation.count(SegmentLabel::Object), c.unsure), (s.points.len(), Some(why)), "side seen {wall}");
        let c = check(&s, Some(&Seeds { positive: Vec::new(), negative: vec![Vec3::new(50.0, 10.0, 25.0)] }));
        assert!(s.kept(&c.segmentation, Part::Object) >= 0.99 && s.kept(&c.segmentation, Part::Board) <= 0.02, "side seen {wall}");
    }
    // A table that bends away (radius 1000 mm) under a block: whole, and only a plane is named.
    let mut b = Build::new(54);
    let mut flat = Build::new(54);
    flat.level(Part::Table, 0.0, [-90.0, 90.0], [-90.0, 90.0], 1.0, |q| q.x.abs() > 20.0 || q.y.abs() > 15.0);
    for p in &flat.s.points {
        let q = p.truncate();
        b.add(Part::Table, q.extend(p.z - q.length_squared() / 2000.0), (q / 1000.0).extend(1.0).normalize());
    }
    b.block(Part::Object, [-20.0, 20.0], [-15.0, 15.0], [0.05, 25.0]);
    let c = check(&b.s, None);
    assert_eq!((c.segmentation.count(SegmentLabel::Object), c.unsure), (b.s.points.len(), Some(Unsure::OnlyThePlane)), "{:?}", c.plane);
    // Table to one side of a box only: whatever is cut, it says so.
    let mut b = Build::new(55);
    b.level(Part::Table, 0.0, [20.7, 90.0], [-15.0, 15.0], 1.0, |_| true);
    b.block(Part::Object, [-20.0, 20.0], [-15.0, 15.0], [0.05, 25.0]);
    let c = check(&b.s, None);
    assert!(c.unsure.is_some() && b.s.kept(&c.segmentation, Part::Object) >= 0.99, "{:?}", c.unsure);
}
