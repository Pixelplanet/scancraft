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
    // (Little table and nothing else on it: noted as that.)
    assert!(c.unsure == Some(Unsure::BareTable) && s.kept(&c.segmentation, Part::Object) >= 0.99 && s.kept(&c.segmentation, Part::Table) <= 0.02, "tray: {:?}", c.unsure);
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
            // (Noted: another plate of the same height beside it looks the same.)
            assert_eq!((s.kept(&c.segmentation, Part::Marker), c.unsure), (0.0, Some(Unsure::Joined)), "gap {gap}");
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
    let c = check(&s, None);
    assert_eq!((s.kept(&c.segmentation, Part::Object), c.unsure), (1.0, Some(Unsure::Joined)), "cylinder");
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

// ---- Second review: clicks on one of several pieces, pieces across a gap, plates that are parts.

type Rect = ([f32; 2], [f32; 2]);

fn within(r: &Rect, q: Vec2) -> bool {
    (r.0[0]..=r.0[1]).contains(&q.x) && (r.1[0]..=r.1[1]).contains(&q.y)
}

/// A flat piece `r` with its top at `z` and round bosses (middle, radius, top) on it; its sides seen or not.
fn plate(b: &mut Build, part: Part, r: Rect, z: f32, bosses: &[(Vec2, f32, f32)], side: bool) {
    b.level(part, z, r.0, r.1, 1.0, |q| bosses.iter().all(|(c, radius, _)| c.distance(q) > *radius));
    if side {
        b.sides(part, r.0, r.1, [0.05, z]);
    }
    for &(c, radius, top) in bosses {
        b.round(part, c, radius, [z, top], 1.0);
        b.level(part, top, [c.x - radius, c.x + radius], [c.y - radius, c.y + radius], 1.0, |q| c.distance(q) <= radius);
    }
}

fn table_round(b: &mut Build, x: [f32; 2], y: [f32; 2], under: &[Rect]) {
    b.level(Part::Table, 0.0, x, y, 1.0, |q| !under.iter().any(|r| within(&([r.0[0] - 0.4, r.0[1] + 0.4], [r.1[0] - 0.4, r.1[1] + 0.4]), q)));
}

fn exclude(p: Vec3) -> Seeds {
    Seeds { positive: Vec::new(), negative: vec![p] }
}

/// Two flat pieces, tops 0.5 mm apart: the part (left) with a boss, the other one with one too, or plain.
fn two_flat_pieces(t: f32, gap: f32, bossed: bool, side: bool) -> (Scene, Rect) {
    let mut b = Build::new(61);
    let left = ([-60.0, 0.0], [-24.0, 24.0]);
    let right = ([gap, gap + 50.0], [-24.0, 24.0]);
    table_round(&mut b, [-90.0, gap + 80.0], [-55.0, 55.0], &[left, right]);
    plate(&mut b, Part::Object, left, t, &[(Vec2::new(-26.0, 2.0), 9.0, t + 9.0)], side);
    let on = [(Vec2::new(gap + 25.0, 2.0), 9.0, t + 9.5)];
    plate(&mut b, Part::Clutter, right, t + 0.5, if bossed { &on } else { &[] }, side);
    (b.s, right)
}

#[test]
fn a_click_on_another_piece_never_cuts_the_part() {
    // The face clicked was looked for in all pieces, and everything below it went: 9-21 % of the part was left.
    for (t, gap, bossed) in [(3.0, 6.0, true), (5.0, 20.0, true), (12.0, 60.0, true), (4.0, 8.0, false), (12.0, 30.0, false)] {
        let (s, right) = two_flat_pieces(t, gap, bossed, true);
        let first = check(&s, None);
        assert!(s.kept(&first.segmentation, Part::Clutter) >= 0.99 && first.unsure != Some(Unsure::RaisedPlate), "both are kept at first: {:?}", first.unsure);
        for (r, m) in frames().into_iter().take(2) {
            let s = Scene { points: s.points.clone(), normals: s.normals.clone(), parts: s.parts.clone() }.transformed(r, m);
            for (what, at) in [("top", Vec3::new(gap + 6.0, -15.0, t + 0.5)), ("side", Vec3::new(right.0[1], 3.5, 0.5 * t)), ("near side", Vec3::new(gap, 3.5, 0.5 * t))] {
                let c = check(&s, Some(&exclude(r * at + m)));
                let (part, other) = (s.kept(&c.segmentation, Part::Object), s.kept(&c.segmentation, Part::Clutter));
                // (What stands on a plate whose top is clicked stays: it may be the part. One more click takes
                // it. A click on the side takes a plate alone only when the note says that there is one.)
                assert!(part >= 0.99 && other <= if what == "top" { 0.35 } else { 0.01 }, "{t} mm, gap {gap}, bossed {bossed}, {what}: part {part}, other {other}");
                assert_eq!(s.kept(&c.segmentation, Part::Table), 0.0, "{what}");
            }
            if bossed {
                let both = Seeds { positive: Vec::new(), negative: [Vec3::new(gap + 6.0, -15.0, t + 0.5), Vec3::new(gap + 25.0, 2.0, t + 9.5)].map(|p| r * p + m).to_vec() };
                let c = check(&s, Some(&both));
                assert!(s.kept(&c.segmentation, Part::Object) >= 0.99 && s.kept(&c.segmentation, Part::Clutter) <= 0.01, "{t} mm: plate and boss clicked");
                // Both plates clicked: what stands on each stays.
                let plates = Seeds { positive: Vec::new(), negative: [Vec3::new(gap + 6.0, -15.0, t + 0.5), Vec3::new(-50.0, -15.0, t)].map(|p| r * p + m).to_vec() };
                let c = check(&s, Some(&plates));
                for part in [Part::Object, Part::Clutter] {
                    assert!((0.05..0.35).contains(&s.kept(&c.segmentation, part)), "{t} mm, both plates clicked: {part:?} {}", s.kept(&c.segmentation, part));
                }
            }
        }
    }
}

#[test]
fn a_click_on_a_plate_takes_all_of_it_and_nothing_that_stands_on_it() {
    // The disc's side was seen apart from its top, and the part's foot was not seen: four pieces.
    let whole = on_disc(25.0, 60.0, true);
    let s = only(&whole, |i| {
        let z = whole.points[i].z;
        !(whole.parts[i] == Part::Board && (20.0..24.9).contains(&z) || whole.parts[i] == Part::Object && z < 28.0)
    });
    for click in [Vec3::new(50.0, 10.0, 25.0), Vec3::new(70.0, 0.0, 10.0)] {
        let c = check(&s, Some(&exclude(click)));
        assert!(s.kept(&c.segmentation, Part::Object) >= 0.99, "{click}: part {}", s.kept(&c.segmentation, Part::Object));
        assert!(s.kept(&c.segmentation, Part::Board) <= 0.02, "{click}: disc {}", s.kept(&c.segmentation, Part::Board));
    }
    // A second object on the desk, as large as the part: a click on the disc leaves it alone.
    let mut b = Build::new(62);
    let s = on_disc(25.0, 60.0, true);
    for i in (0..s.points.len()).filter(|&i| s.parts[i] != Part::Table || !within(&([80.0, 125.0], [-20.0, 20.0]), s.points[i].truncate())) {
        b.s.add(s.parts[i], s.points[i], s.normals[i]);
    }
    b.block(Part::Clutter, [80.4, 124.6], [-19.6, 19.6], [0.05, 60.0]);
    let c = check(&b.s, None);
    assert!(c.unsure == Some(Unsure::RaisedPlate) && b.s.kept(&c.segmentation, Part::Clutter) >= 0.99, "{:?}", c.unsure);
    for click in [Vec3::new(50.0, 10.0, 25.0), Vec3::new(-70.0, 0.0, 12.0)] {
        let c = check(&b.s, Some(&exclude(click)));
        let kept = [Part::Object, Part::Clutter, Part::Board].map(|p| b.s.kept(&c.segmentation, p));
        assert!(kept[0] >= 0.99 && kept[1] >= 0.99 && kept[2] <= 0.02, "{click}: {kept:?}");
    }
    // Two clicks: the disc and the disc's part. The lowest face counts, the part is what is left of both.
    let c = check(&s, Some(&Seeds { positive: Vec::new(), negative: vec![Vec3::new(0.0, 0.0, 33.0), Vec3::new(50.0, 10.0, 25.0)] }));
    assert!(s.kept(&c.segmentation, Part::Board) <= 0.02, "disc {}", s.kept(&c.segmentation, Part::Board));
}

#[test]
fn a_piece_across_a_gap_that_was_not_seen_is_kept_with_a_note() {
    // A steep view: the tops of a plate and of a block beside it, neither the gap nor their sides. The same
    // points could be one part crossed by a dark line.
    for (t, gap) in [(3.0, 5.0), (3.0, 7.0), (10.0, 5.0), (10.0, 8.5)] {
        for twin in [false, true] {
            let mut b = Build::new(63);
            let left = ([-100.0, 0.0], [-30.0, 30.0]);
            let right = if twin { ([gap, gap + 100.0], [-30.0, 30.0]) } else { ([gap, gap + 24.0], [-8.0, 8.0]) };
            table_round(&mut b, [-150.0, 160.0], [-80.0, 80.0], &[left, right, ([0.0, gap], [-30.0, 30.0])]);
            plate(&mut b, Part::Object, left, t, &[], false);
            plate(&mut b, Part::Clutter, right, t, &[], false);
            let c = check(&b.s, None);
            assert!(b.s.kept(&c.segmentation, Part::Object) >= 0.99, "{t} mm, gap {gap}: part {}", b.s.kept(&c.segmentation, Part::Object));
            let other = b.s.kept(&c.segmentation, Part::Clutter);
            assert!(other <= 0.01 || other >= 0.99 && c.unsure == Some(Unsure::Joined), "{t} mm, gap {gap}, twin {twin}: {other} of the other piece, {:?}", c.unsure);
            // One click takes the other piece away, and only it.
            let c = check(&b.s, Some(&exclude(Vec3::new(gap + 12.0, 0.0, t))));
            assert!(b.s.kept(&c.segmentation, Part::Object) >= 0.99 && b.s.kept(&c.segmentation, Part::Clutter) <= 0.01 && c.unsure.is_none(), "{t} mm, gap {gap}, twin {twin}: clicked, {:?}", c.unsure);
        }
    }
    assert!(!whole_by_default(Some(Unsure::Joined), 10, 100), "the note is no doubt about the table");
    // A sticker alone in its empty ring joins too, and is no other piece.
    let mut b = Build::new(64);
    let left = ([-60.0, 60.0], [-40.0, 40.0]);
    table_round(&mut b, [-100.0, 100.0], [-80.0, 80.0], &[left]);
    b.level(Part::Object, 10.0, left.0, left.1, 1.0, |q| !(5.0..8.0).contains(&q.length()));
    b.sides(Part::Object, left.0, left.1, [0.05, 10.0]);
    let c = check(&b.s, None);
    assert_eq!((b.s.kept(&c.segmentation, Part::Object), c.unsure), (1.0, None));
}

#[test]
fn what_joins_across_a_gap() {
    // One 1 mm cell per point. `a` is the object: 40 x 40 at height 0, its edge at x = 0.
    let table = SupportPlane { point: Vec3::new(0.0, 0.0, -10.0), normal: Vec3::Z };
    let patch = |x: [f32; 2], y: [f32; 2], z: f32, n: Vec3| -> Vec<(Vec3, Vec3)> {
        let count = |r: [f32; 2]| (r[1] - r[0]).round() as i32;
        (0..count(x)).flat_map(|i| (0..count(y)).map(move |j| (Vec3::new(x[0] + i as f32 + 0.5, y[0] + j as f32 + 0.5, z + 0.5), n))).collect()
    };
    let joins = |piece: &[(Vec3, Vec3)], with_normals: bool, with_table: bool| {
        let a = patch([-40.0, 0.0], [-20.0, 20.0], 0.0, Vec3::Z);
        let points: Vec<Vec3> = a.iter().chain(piece).map(|p| p.0).collect();
        let normals: Vec<Vec3> = a.iter().chain(piece).map(|p| p.1).collect();
        let pieces = [(0..a.len()).collect::<Vec<_>>(), (a.len()..points.len()).collect()];
        let mut chosen = vec![0];
        let size = gaps::Gaps::new(with_normals.then_some(&normals[..]), with_table.then_some(table)).join(&points, &pieces, &mut chosen, &HashSet::new());
        assert_eq!(size, if chosen.len() == 2 { piece.len() } else { 0 }, "a joined piece beside the object is counted");
        chosen.len() == 2
    };
    let yes = |piece: &[(Vec3, Vec3)]| joins(piece, true, true);
    let level = |x: [f32; 2], y: [f32; 2], z: f32| patch(x, y, z, Vec3::Z);
    // The gap (from cell middle to cell middle): 8 mm yes, 12 mm no.
    assert!(yes(&level([7.0, 37.0], [-15.0, 15.0], 0.0)) && !yes(&level([11.0, 41.0], [-15.0, 15.0], 0.0)));
    // The height across 5 mm: 0.5 mm yes, 1.2 mm no. Facing the other way or sideways: no.
    assert!(yes(&level([4.0, 34.0], [-15.0, 15.0], 0.5)) && !yes(&level([4.0, 34.0], [-15.0, 15.0], 1.2)));
    assert!(!yes(&patch([4.0, 34.0], [-15.0, 15.0], 0.0, -Vec3::Z)) && !yes(&patch([4.0, 34.0], [-15.0, 15.0], 0.0, Vec3::Y)));
    // Only the rows next to the gap count: a surface that goes on behind a step is another one.
    let behind_a_step = [level([2.0, 8.0], [-15.0, 15.0], 3.0), level([8.0, 38.0], [-15.0, 15.0], 0.0)].concat();
    assert!(!yes(&behind_a_step));
    // A tongue two cells wide is too little of a large piece, four cells wide is enough.
    let tongue = |half: f32| [level([4.0, 8.0], [-half, half], 0.0), level([8.0, 38.0], [-15.0, 15.0], 5.0)].concat();
    assert!(!yes(&tongue(1.0)) && yes(&tongue(2.0)));
    // ...and too little of a long edge that lies elsewhere.
    let notched = |half: f32| [level([4.0, 8.0], [-half, half], 0.0), level([4.0, 8.0], [half, 40.0], 2.0), level([4.0, 8.0], [-40.0, -half], 2.0), level([8.0, 38.0], [-15.0, 15.0], 5.0)].concat();
    assert!(!yes(&notched(1.5)) && yes(&notched(8.0)));
    // A crumb needs more: 4 x 4 cells are not enough, 8 x 8 are.
    assert!(!yes(&level([4.0, 8.0], [-2.0, 2.0], 0.0)) && yes(&level([4.0, 12.0], [-4.0, 4.0], 0.0)));
    // Without normals the height over the table says it; without a table too nothing does.
    let (same, higher) = (level([4.0, 34.0], [-15.0, 15.0], 0.0), level([4.0, 34.0], [-15.0, 15.0], 1.2));
    assert!(joins(&same, false, true) && !joins(&higher, false, true) && !joins(&same, false, false));
}

#[test]
fn a_plate_with_bosses_ribs_or_a_hub_is_no_board() {
    let corners = [[-36.0, -22.0], [36.0, -22.0], [-36.0, 22.0], [36.0, 22.0]].map(Vec2::from);
    let r = ([-50.0, 50.0], [-35.0, 35.0]);
    let on_a_table = |t: f32| {
        let mut b = Build::new(65);
        table_round(&mut b, [-100.0, 100.0], [-85.0, 85.0], &[r]);
        (b, t)
    };
    for t in [3.2, 5.0, 8.0, 12.0] {
        let (mut b, t) = on_a_table(t);
        plate(&mut b, Part::Object, r, t, &corners.map(|c| (c, 6.0, t + 10.0)), true);
        let c = check(&b.s, None);
        assert!(c.unsure.is_none() && b.s.kept(&c.segmentation, Part::Object) >= 0.99, "{t} mm, four bosses: {:?}", c.unsure);
    }
    for t in [3.2, 5.0, 8.0] {
        for (what, rects) in [("ribs", vec![([-26.0, -23.0], [-28.0, 28.0]), ([-1.5, 1.5], [-28.0, 28.0]), ([23.0, 26.0], [-28.0, 28.0])]), ("hub", vec![([-15.0, 15.0], [-10.0, 10.0])])] {
            let (mut b, t) = on_a_table(t);
            b.level(Part::Object, t, r.0, r.1, 1.0, |q| !rects.iter().any(|k: &Rect| within(k, q)));
            b.sides(Part::Object, r.0, r.1, [0.05, t]);
            for k in &rects {
                b.block(Part::Object, k.0, k.1, [t, t + 10.0]);
            }
            let c = check(&b.s, None);
            assert!(c.unsure.is_none() && b.s.kept(&c.segmentation, Part::Object) >= 0.99, "{t} mm, {what}: {:?}", c.unsure);
        }
    }
    // Under 3 mm nothing is a board, whatever stands on it.
    let s = on_disc(2.2, 40.0, true);
    let c = check(&s, None);
    assert!(c.unsure.is_none() && s.kept(&c.segmentation, Part::Board) >= 0.99, "{:?}", c.unsure);
}

#[test]
fn a_flange_cut_from_its_own_plate_is_named() {
    // Its side was not seen and there is no table. The hub has more points than the plate.
    for (r, hub) in [(([-50.0, 50.0], [-30.0, 30.0]), ([-20.0, 20.0], [-20.0, 20.0])), (([-45.0, 45.0], [-30.0, 30.0]), ([-25.0, 25.0], [-18.0, 18.0]))] {
        let mut b = Build::new(66);
        b.level(Part::Object, 4.0, r.0, r.1, 1.0, |q| !within(&hub, q));
        b.block(Part::Object, hub.0, hub.1, [4.0, 34.0]);
        let c = check(&b.s, None);
        // (With bosses beside the hub it cannot be told from a small table with blocks: no note.)
        assert!(b.s.kept(&c.segmentation, Part::Object) == 1.0 || c.unsure == Some(Unsure::BareTable), "{} kept without a word", b.s.kept(&c.segmentation, Part::Object));
    }
}

#[test]
fn a_doubt_ends_with_the_users_click_and_the_limits_of_the_doubts_hold() {
    // A small table with one block: cut with the note, and a click on the block settles it.
    let small = |half: [f32; 2]| {
        let mut b = Build::new(67);
        let block = ([-12.0, 12.0], [-10.0, 10.0]);
        table_round(&mut b, [-half[0], half[0]], [-half[1], half[1]], &[block]);
        b.block(Part::Object, block.0, block.1, [0.05, 18.0]);
        b.s
    };
    let s = small([45.0, 40.0]);
    assert_eq!(check(&s, None).unsure, Some(Unsure::BareTable));
    let c = check(&s, Some(&Seeds { positive: vec![Vec3::new(0.0, 0.0, 18.0)], negative: Vec::new() }));
    assert_eq!((c.unsure, s.kept(&c.segmentation, Part::Object)), (None, 1.0));
    // A plane of 210 cm2 is a table (up to 180 cm2 it may be a part).
    assert_eq!(check(&small([75.0, 70.0]), None).unsure, None);
    // A plate alone with a 10 mm side in view is a part, with a 25 mm one it may be a turntable.
    for (h, why) in [(10.0, None), (25.0, Some(Unsure::RaisedPlate))] {
        assert_eq!(check(&on_disc(h, 0.0, true), None).unsure, why, "{h} mm");
    }
}

#[test]
fn clicks_on_a_disc_crossed_by_an_unseen_strip_keep_the_part() {
    // The strip cuts part and disc; little of the disc's top shows on the smaller side, and the part stands
    // at its open edge there.
    let mut b = Build::new(71);
    let (r, h) = (60.0, 25.0);
    let part = ([-52.0, 30.0], [-42.0, 20.0]);
    b.level(Part::Board, h, [-r, r], [-r, r], 1.0, |q| q.length() <= r && !within(&part, q));
    b.round(Part::Board, Vec2::ZERO, r, [0.05, h], 1.0);
    b.level(Part::Table, 0.0, [-120.0, 120.0], [-120.0, 120.0], 1.0, |q| q.length() > r + 0.7);
    b.block(Part::Object, part.0, part.1, [h + 0.05, h + 20.0]);
    let s = only(&b.s, |i| (b.s.points[i].x + 22.0).abs() > 4.0);
    let c = check(&s, None);
    assert!(c.unsure == Some(Unsure::RaisedPlate) && s.kept(&c.segmentation, Part::Object) == 1.0);
    for click in [Vec3::new(-40.0, 40.0, h), Vec3::new(-60.0, 0.0, 12.0), Vec3::new(45.0, 0.0, h), Vec3::new(60.0, 0.0, 12.0)] {
        let c = check(&s, Some(&exclude(click)));
        let disc = s.kept(&c.segmentation, Part::Board);
        assert!(s.kept(&c.segmentation, Part::Object) >= 0.99 && disc < 0.9, "{click}: part {}, disc {disc}", s.kept(&c.segmentation, Part::Object));
    }
    // A block beside the part's smaller half, much larger than that half: the click must not choose between them.
    let high = ([-46.0, -27.0], [22.0, 36.0]);
    b.s = only(&b.s, |i| b.s.parts[i] != Part::Board || !within(&high, b.s.points[i].truncate()) || b.s.points[i].z < h - 1.0);
    b.block(Part::Clutter, high.0, high.1, [h + 0.05, h + 200.0]);
    let s = only(&b.s, |i| (b.s.points[i].x + 22.0).abs() > 4.0);
    let c = check(&s, Some(&exclude(Vec3::new(-60.0, 0.0, 12.0))));
    assert!(s.kept(&c.segmentation, Part::Object) >= 0.99, "with a block: part {}", s.kept(&c.segmentation, Part::Object));
}

#[test]
fn several_clicks_and_clicks_without_a_table() {
    // A plate with a boss on a disc: its top is a raised face too. The lowest one clicked counts, in any order.
    let mut b = Build::new(72);
    let part = ([-30.0, 40.0], [-25.0, 25.0]);
    let on_disc_top = |q: Vec2| q.length() <= 70.0;
    b.level(Part::Board, 20.0, [-70.0, 70.0], [-70.0, 70.0], 1.0, |q| on_disc_top(q) && !within(&part, q));
    b.round(Part::Board, Vec2::ZERO, 70.0, [0.05, 20.0], 1.0);
    b.level(Part::Table, 0.0, [-130.0, 130.0], [-130.0, 130.0], 1.0, |q| q.length() > 70.7 && !within(&([89.6, 125.4], [-20.4, 20.4]), q));
    b.level(Part::Object, 26.0, part.0, part.1, 1.0, |q| q.distance(Vec2::new(5.0, 0.0)) > 8.0);
    b.sides(Part::Object, part.0, part.1, [20.05, 26.0]);
    b.round(Part::Object, Vec2::new(5.0, 0.0), 8.0, [26.0, 36.0], 1.0);
    b.level(Part::Object, 36.0, [-3.0, 13.0], [-8.0, 8.0], 1.0, |q| q.distance(Vec2::new(5.0, 0.0)) <= 8.0);
    let mut low = Build::new(72);
    low.s = only(&b.s, |_| true);
    b.block(Part::Clutter, [90.0, 125.0], [-20.0, 20.0], [0.05, 75.0]);
    low.block(Part::Clutter, [90.0, 125.0], [-20.0, 20.0], [0.05, 40.0]);
    let (top, disc, block) = (Vec3::new(-20.0, 15.0, 26.0), Vec3::new(-50.0, 0.0, 20.0), Vec3::new(105.0, 0.0, 75.0));
    for (clicks, blocks) in [(vec![top, disc], true), (vec![disc, top], true), (vec![disc, block], false), (vec![block, disc], false)] {
        let c = check(&b.s, Some(&Seeds { positive: Vec::new(), negative: clicks.clone() }));
        let kept = [Part::Object, Part::Board, Part::Clutter].map(|p| b.s.kept(&c.segmentation, p));
        assert!(kept[0] >= 0.99 && kept[1] <= 0.02 && if blocks { kept[2] >= 0.99 } else { kept[2] <= 0.01 }, "{clicks:?}: {kept:?}");
    }
    // A smaller block was left out at first: it does not come in with a click on the disc.
    for seeds in [None, Some(exclude(disc))] {
        let c = check(&low.s, seeds.as_ref());
        assert_eq!((low.s.kept(&c.segmentation, Part::Object), low.s.kept(&c.segmentation, Part::Clutter)), (1.0, 0.0), "{seeds:?}");
    }
    // A turntable without a desk, clicked on its side.
    let s = on_disc(25.0, 0.0, true);
    let c = check(&s, Some(&exclude(Vec3::new(70.0, 0.0, 12.0))));
    assert!(s.kept(&c.segmentation, Part::Object) >= 0.99 && s.kept(&c.segmentation, Part::Board) <= 0.02, "part {}, disc {}", s.kept(&c.segmentation, Part::Object), s.kept(&c.segmentation, Part::Board));
    // A plate without its side and without a table is kept whole; a click on a loose block takes only that.
    let mut b = Build::new(73);
    b.s = bossed_plate(6.0, false);
    b.block(Part::Clutter, [70.0, 85.0], [-7.0, 7.0], [3.0, 12.0]);
    let c = check(&b.s, None);
    assert_eq!((c.segmentation.count(SegmentLabel::Object), c.unsure), (b.s.points.len(), Some(Unsure::OnlyThePlane)));
    let c = check(&b.s, Some(&exclude(Vec3::new(77.0, 0.0, 12.0))));
    assert_eq!((b.s.kept(&c.segmentation, Part::Object), b.s.kept(&c.segmentation, Part::Clutter)), (1.0, 0.0));
}

#[test]
fn which_note_is_given() {
    let r = ([-60.0, 60.0], [-40.0, 40.0]);
    let with = |b: &mut Build, under: &[Rect]| table_round(b, [-100.0, 160.0], [-90.0, 90.0], under);
    // Two objects of the same size and one of them crossed by a strip: the choice between them matters more.
    let mut b = Build::new(74);
    let two = [([-80.0, -20.0], [-30.0, 30.0]), ([20.0, 80.0], [-30.0, 30.0])];
    with(&mut b, &two);
    b.block(Part::Object, two[0].0, two[0].1, [0.05, 15.0]);
    b.block(Part::Clutter, two[1].0, two[1].1, [0.05, 15.0]);
    let s = only(&b.s, |i| (b.s.points[i].x + 62.0).abs() > 2.0 && (b.s.points[i].x - 62.0).abs() > 2.0);
    let c = check(&s, None);
    assert_eq!((c.unsure, s.kept(&c.segmentation, Part::Object), s.kept(&c.segmentation, Part::Clutter)), (Some(Unsure::CloseCall), 1.0, 1.0));
    // The level top of a small block, higher than the plate beside it, its sides not seen: it floats over the
    // table like a fragment of the part. Kept, so it is named; a curved fragment is none of that.
    let top = ([64.0, 76.0], [-6.0, 6.0]);
    let floating = |curved: bool| {
        let mut b = Build::new(75);
        with(&mut b, &[r, top]);
        plate(&mut b, Part::Object, r, 6.0, &[], true);
        for i in 0..=17 {
            for j in 0..=17 {
                let q = Vec2::new(64.0 + 0.7 * i as f32, -6.0 + 0.7 * j as f32);
                let a = if curved { 0.9 - (q.x - 64.0) / 12.0 } else { 0.0 };
                let z = if curved { 9.0 + 12.0 * (a.cos() - 0.9f32.cos()) } else { 7.2 };
                b.add(Part::Clutter, q.extend(z), Vec3::new(-a.sin(), 0.0, a.cos()));
            }
        }
        b.s
    };
    for (curved, why) in [(false, Some(Unsure::Joined)), (true, None)] {
        let s = floating(curved);
        let c = check(&s, None);
        assert_eq!((s.kept(&c.segmentation, Part::Clutter), c.unsure), (1.0, why), "curved {curved}");
    }
    // Bosses near the middle of a 12 mm plate, a hub on a thin one no larger than a part, and a small hub on a
    // thin large one: parts, not boards.
    let hub = |half: [f32; 2], t: f32, on: &[Rect]| {
        let mut b = Build::new(76);
        let r = ([-half[0], half[0]], [-half[1], half[1]]);
        table_round(&mut b, [-half[0] - 60.0, half[0] + 60.0], [-half[1] - 60.0, half[1] + 60.0], &[r]);
        b.level(Part::Object, t, r.0, r.1, 1.0, |q| !on.iter().any(|k| within(k, q)));
        b.sides(Part::Object, r.0, r.1, [0.05, t]);
        for k in on {
            b.block(Part::Object, k.0, k.1, [t, t + 10.0]);
        }
        check(&b.s, None).unsure
    };
    assert_eq!(hub([60.0, 45.0], 12.0, &[([-15.0, -3.0], [-6.0, 6.0]), ([6.0, 18.0], [-6.0, 6.0])]), None);
    assert_eq!(hub([50.0, 40.0], 5.0, &[([-18.0, 18.0], [-15.0, 15.0])]), None);
    assert_eq!(hub([68.0, 52.0], 5.0, &[([-14.0, 14.0], [-10.0, 10.0])]), None);
    assert_eq!(hub([68.0, 52.0], 5.0, &[([-20.0, 20.0], [-15.0, 15.0])]), Some(Unsure::RaisedPlate));
}

// ---- Clicks one after another, and the owner's kind of table.

/// A disc of radius 75 mm with its top at 20 mm, the part (a plate with a boss, or plain) and a second plate as
/// high as the part's on it, 7 mm apart; with a desk round it, or only the upper `side` of the disc.
fn two_on_a_disc(bosses: [bool; 2], desk: bool, side: f32) -> Scene {
    let mut b = Build::new(81);
    if desk {
        b.level(Part::Table, 0.0, [-110.0, 110.0], [-110.0, 110.0], 1.0, |q| q.length() > 75.5);
    }
    b.round(Part::Board, Vec2::ZERO, 75.0, [20.0 - side, 20.0], 1.0);
    let rects = [([-50.0, 5.0], [-25.0, 25.0]), ([12.0, 45.0], [-25.0, 25.0])];
    b.level(Part::Board, 20.0, [-75.0, 75.0], [-75.0, 75.0], 1.0, |q| q.length() <= 75.0 && !rects.iter().any(|r| within(r, q)));
    for ((part, r), boss) in [Part::Object, Part::Clutter].into_iter().zip(&rects).zip(bosses) {
        let c = Vec2::new(0.5 * (r.0[0] + r.0[1]), 0.0);
        b.level(part, 24.0, r.0, r.1, 1.0, |q| !boss || c.distance(q) > 8.0);
        b.sides(part, r.0, r.1, [20.05, 24.0]);
        if boss {
            b.round(part, c, 8.0, [24.0, 34.0], 1.0);
            b.level(part, 34.0, [c.x - 8.0, c.x + 8.0], [-8.0, 8.0], 1.0, |q| c.distance(q) <= 8.0);
        }
    }
    b.s
}

#[test]
fn an_exclude_click_on_a_second_part_on_the_turntable_takes_it_alone() {
    // The disc connects the two: the click took everything, or, with a boss on the part, cut the part at the
    // height clicked (17 % left).
    let (top, side, disc) = (Vec3::new(30.0, 18.0, 24.0), Vec3::new(45.0, 0.0, 22.0), Vec3::new(0.0, 60.0, 20.0));
    // (The last one is a low disc without a desk: kept whole without a note, as a plate with bosses would be.)
    for (bosses, desk, depth) in [([true, false], true, 20.0), ([false, false], true, 20.0), ([true, false], false, 20.0), ([true, true], true, 20.0), ([true, false], false, 8.0)] {
        let s = two_on_a_disc(bosses, desk, depth);
        let first = check(&s, None);
        assert_eq!((first.unsure, s.kept(&first.segmentation, Part::Board)), ((depth > 15.0).then_some(Unsure::RaisedPlate), 1.0), "bosses {bosses:?}, desk {desk}");
        let clicks = |at: &[Vec3]| {
            let c = check(&s, Some(&Seeds { positive: Vec::new(), negative: at.to_vec() }));
            [Part::Object, Part::Clutter, Part::Board, Part::Table].map(|p| s.kept(&c.segmentation, p))
        };
        // (The last half millimetre of its foot stays with the disc; a boss on it needs its own click.)
        let most = if bosses[1] { 0.35 } else { 0.08 };
        for at in [top, side] {
            let k = clicks(&[at]);
            assert!(k[0] >= 0.99 && k[1] <= most && k[2] >= 0.99 && k[3] <= 0.01, "bosses {bosses:?}, desk {desk}, click {at}: {k:?}");
        }
        // With the disc clicked too, before or after it, only the part is left (and the other one's boss).
        for at in [[top, disc], [disc, top], [side, disc]] {
            let k = clicks(&at);
            assert!(k[0] >= 0.99 && k[1] <= if bosses[1] { most } else { 0.01 } && k[2] <= 0.02 && k[3] <= 0.01, "bosses {bosses:?}, desk {desk}, clicks {at:?}: {k:?}");
        }
        // A keep click on the part as well: the same.
        let c = check(&s, Some(&Seeds { positive: vec![Vec3::new(-40.0, 18.0, 24.0)], negative: vec![top] }));
        assert!(s.kept(&c.segmentation, Part::Object) >= 0.99 && s.kept(&c.segmentation, Part::Clutter) <= most, "bosses {bosses:?}, desk {desk}: with a keep click");
        if bosses[1] {
            let k = clicks(&[top, Vec3::new(28.5, 0.0, 34.0)]);
            assert!(k[0] >= 0.99 && k[1] <= 0.08 && k[2] >= 0.99, "plate and boss: {k:?}");
        }
    }
}

#[test]
fn clicks_never_empty_a_pass() {
    // Two plates scanned without their table: "not this one" and "this one" both leave the other thing alone.
    let mut b = Build::new(82);
    let (left, right) = (([-40.0, 20.0], [-30.0, 30.0]), ([26.0, 60.0], [-30.0, 30.0]));
    plate(&mut b, Part::Object, left, 4.0, &[], true);
    plate(&mut b, Part::Clutter, right, 4.0, &[], true);
    for (r, m) in frames().into_iter().take(3) {
        let s = Scene { points: b.s.points.clone(), normals: b.s.normals.clone(), parts: b.s.parts.clone() }.transformed(r, m);
        let (part, other) = (r * Vec3::new(-10.0, 0.0, 4.0) + m, r * Vec3::new(45.0, 0.0, 4.0) + m);
        // (The last one: the same piece excluded and kept. Exclude wins, and the other one stays.)
        for seeds in [exclude(other), Seeds { positive: vec![part], negative: Vec::new() }, Seeds { positive: vec![other], negative: vec![other] }] {
            let c = check(&s, Some(&seeds));
            assert!(s.kept(&c.segmentation, Part::Object) >= 0.99 && s.kept(&c.segmentation, Part::Clutter) <= 0.01, "{seeds:?}");
        }
        let c = check(&s, Some(&Seeds { positive: Vec::new(), negative: vec![part, other] }));
        assert_eq!(c.segmentation.count(SegmentLabel::Object), 0, "both excluded");
    }
    // A frame with a block on it, chosen at first because it is larger than the part inside: once frame and block are
    // excluded the part is next.
    let mut b = Build::new(83);
    let bars = [([-10.0, 90.0], [-10.0, 4.0]), ([-10.0, 90.0], [66.0, 80.0]), ([-10.0, 4.0], [4.7, 65.3]), ([76.0, 90.0], [4.7, 65.3])];
    let part = ([15.0, 65.0], [20.0, 50.0]);
    let block: Rect = ([-8.0, 2.0], [-8.0, 2.0]);
    table_round(&mut b, [-70.0, 150.0], [-70.0, 140.0], &[bars[0], bars[1], bars[2], bars[3], part]);
    for r in bars {
        b.level(Part::Clutter, 5.0, r.0, r.1, 1.0, |q| !within(&block, q));
        b.sides(Part::Clutter, r.0, r.1, [0.05, 5.0]);
    }
    b.block(Part::Clutter, block.0, block.1, [5.0, 17.0]);
    plate(&mut b, Part::Object, part, 4.2, &[], true);
    let both = Seeds { positive: Vec::new(), negative: vec![Vec3::new(40.0, -3.0, 5.0), Vec3::new(-3.0, -3.0, 17.0)] };
    let c = check(&b.s, Some(&both));
    assert!(b.s.kept(&c.segmentation, Part::Object) >= 0.99 && b.s.kept(&c.segmentation, Part::Clutter) <= 0.01, "the next object");
}

#[test]
fn a_table_that_sags_at_its_edge_is_still_a_table() {
    // A real table fades out 0.5 to 1.5 mm low at the border of the scan. That was taken for the wall under a plate's
    // edge, and the pass stayed whole.
    let mut b = Build::new(84);
    let part = ([-30.0, 30.0], [-20.0, 20.0]);
    table_round(&mut b, [-90.0, 90.0], [-60.0, 60.0], &[part]);
    for (x, y) in [([-95.0, -90.7], [-60.0, 60.0]), ([90.7, 95.0], [-60.0, 60.0]), ([-90.0, 90.0], [-65.0, -60.7])] {
        b.level(Part::Table, -0.9, x, y, 1.0, |_| true);
    }
    plate(&mut b, Part::Object, part, 6.0, &[(Vec2::ZERO, 9.0, 16.0)], true);
    let c = check(&b.s, None);
    assert!(c.plane.is_some_and(|e| e.walled >= MAX_WALLED), "it looks like one under the edge: {:?}", c.plane);
    assert!(b.s.kept(&c.segmentation, Part::Object) >= 0.99 && b.s.kept(&c.segmentation, Part::Table) == 0.0 && c.unsure.is_none(), "{:?}", c.unsure);
    // The side of a thin sheet scanned alone is a wall all the same.
    let mut b = Build::new(85);
    plate(&mut b, Part::Object, ([-60.0, 60.0], [-40.0, 40.0]), 1.2, &[(Vec2::ZERO, 9.0, 11.0)], true);
    let c = check(&b.s, None);
    assert_eq!(b.s.kept(&c.segmentation, Part::Object), 1.0, "{:?}", c.plane);
}

#[test]
fn a_large_piece_left_out_without_a_table_is_named() {
    // Two blocks and no table: the larger one is taken, which may be the wrong one. A crumb beside it is no doubt.
    for (size, why) in [(40.0, Some(Unsure::CloseCall)), (8.0, None)] {
        let mut b = Build::new(91);
        b.block(Part::Object, [-30.0, 30.0], [-30.0, 30.0], [0.0, 40.0]);
        b.block(Part::Clutter, [60.0, 60.0 + size], [-size / 2.0, size / 2.0], [10.0, 10.0 + size / 2.0]);
        let c = check(&b.s, None);
        assert_eq!((c.unsure, b.s.kept(&c.segmentation, Part::Object), b.s.kept(&c.segmentation, Part::Clutter)), (why, 1.0, 0.0), "second block {size} mm");
    }
}

#[test]
fn scenery_smeared_round_the_object_does_not_replace_it() {
    // A turntable pass whose still surroundings turned into a ring round the object, larger than the object.
    let mut b = Build::new(92);
    b.block(Part::Object, [-15.0, 15.0], [-12.0, 12.0], [0.0, 40.0]);
    b.round(Part::Clutter, Vec2::ZERO, 90.0, [-10.0, 50.0], 1.0);
    let c = check(&b.s, None);
    assert_eq!((c.segmentation.count(SegmentLabel::Object), c.unsure), (b.s.points.len(), Some(Unsure::CloseCall)));
    // One click says which it is.
    let c = check(&b.s, Some(&Seeds { positive: vec![Vec3::new(0.0, 0.0, 40.0)], negative: Vec::new() }));
    assert_eq!((b.s.kept(&c.segmentation, Part::Object), b.s.kept(&c.segmentation, Part::Clutter)), (1.0, 0.0));
    // A smaller block beside the object is left out as before.
    let mut b = Build::new(93);
    b.block(Part::Object, [-30.0, 30.0], [-30.0, 30.0], [0.0, 40.0]);
    b.block(Part::Clutter, [40.0, 55.0], [-7.0, 7.0], [10.0, 25.0]);
    let c = check(&b.s, None);
    assert_eq!((c.unsure, b.s.kept(&c.segmentation, Part::Object), b.s.kept(&c.segmentation, Part::Clutter)), (None, 1.0, 0.0));
}

// ---- Plate pass without the loose clutter beside it (2026-12-24, R2 of revo-scraper-v1).

/// A 100 x 60 mm plate, `t` mm thick, scanned alone (no table): its top and its four sides. With
/// `bosses`, round bosses on the top. The side in view all round is what makes the plane the
/// face of a plate ([`Verdict::Plate`]).
fn plate_alone(t: f32, bosses: &[(Vec2, f32, f32)]) -> Scene {
    let mut b = Build::new(95);
    let r = ([-50.0, 50.0], [-30.0, 30.0]);
    b.level(Part::Object, t, r.0, r.1, 1.0, |q| bosses.iter().all(|(c, radius, _)| c.distance(q) > *radius));
    b.sides(Part::Object, r.0, r.1, [0.05, t]);
    for &(c, radius, top) in bosses {
        b.round(Part::Object, c, radius, [t, top], 1.0);
        b.level(Part::Object, top, [c.x - radius, c.x + radius], [c.y - radius, c.y + radius], 1.0, |q| c.distance(q) <= radius);
    }
    b.s
}

/// The bossed plate of [`plate_alone`] with one extra block beside it.
fn plate_with_block(x: [f32; 2], y: [f32; 2], z: [f32; 2]) -> Scene {
    let bosses = [(Vec2::new(10.0, 5.0), 6.0, 15.0)];
    let mut b = Build::new(95);
    b.s = plate_alone(3.0, &bosses);
    b.block(Part::Clutter, x, y, z);
    b.s
}

#[test]
fn a_plate_alone_drops_loose_clutter_beside_it() {
    // R2 of revo-scraper-v1: the plate verdict kept all 23 418 points, 590 of them loose pieces
    // 40-96 mm beside the part. The plate's own piece stays; small pieces clearly apart go.
    let bosses = [(Vec2::new(10.0, 5.0), 6.0, 15.0)];
    let s = plate_with_block([95.0, 105.0], [-5.0, 5.0], [0.0, 10.0]);
    let c = check(&s, None);
    assert_eq!(c.unsure, None, "no note: the clutter is clearly apart");
    assert_eq!(s.kept(&c.segmentation, Part::Object), 1.0, "the plate stays whole");
    assert_eq!(s.kept(&c.segmentation, Part::Clutter), 0.0, "the loose block 40 mm beside it goes");
    // Without the rule (the old keep-whole), the clutter stayed: 17 235 points kept, not 16 050.
    assert!(c.segmentation.count(SegmentLabel::Object) < s.points.len(), "not the old keep-whole");
    // The plate alone, no clutter: everything stays, as before.
    let alone = plate_alone(3.0, &bosses);
    let c = check(&alone, None);
    assert_eq!((c.segmentation.count(SegmentLabel::Object), c.unsure), (alone.points.len(), None));
}

#[test]
fn a_plate_alone_keeps_a_small_piece_near_it() {
    // A piece within `cut_join_gap_mm` (2 mm) of the plate stays: losing part surface is worse
    // than keeping clutter. Beyond it, the piece goes.
    let near = plate_with_block([51.8, 58.8], [-5.0, 5.0], [0.0, 10.0]);
    let c = check(&near, None);
    assert_eq!(near.kept(&c.segmentation, Part::Object), 1.0, "the plate stays");
    assert_eq!(near.kept(&c.segmentation, Part::Clutter), 1.0, "the piece 1.8 mm away stays");
    let far = plate_with_block([53.0, 60.0], [-5.0, 5.0], [0.0, 10.0]);
    let c = check(&far, None);
    assert_eq!(far.kept(&c.segmentation, Part::Clutter), 0.0, "the piece 3 mm away goes");
}

#[test]
fn a_plate_in_two_large_patches_is_kept_whole() {
    // Both ends of a flat bar scanned with nothing between: neither patch may go without a note.
    // Each patch has points on the plane, so both stay.
    let bosses = [(Vec2::new(10.0, 5.0), 6.0, 15.0)];
    for gap in [4.0f32, 20.0] {
        let whole = plate_alone(3.0, &bosses);
        let s = only(&whole, |i| (whole.points[i].x).abs() > gap / 2.0);
        let c = check(&s, None);
        assert_eq!(s.kept(&c.segmentation, Part::Object), 1.0, "gap {gap} mm: both patches stay");
    }
    // A small fragment of the plate's own face, far from the main piece: on the plane, so it
    // stays (it is part surface, not clutter).
    let mut b = Build::new(95);
    b.s = plate_alone(3.0, &bosses);
    b.level(Part::Object, 3.0, [80.0, 90.0], [-5.0, 5.0], 1.0, |_| true);
    let s = b.s;
    let c = check(&s, None);
    assert_eq!(s.kept(&c.segmentation, Part::Object), 1.0, "the on-plane fragment stays");
    // A second large piece (a rival part) stays too, with the usual note.
    let s = plate_with_block([70.0, 110.0], [-25.0, 25.0], [0.0, 20.0]);
    let c = check(&s, None);
    assert_eq!(s.kept(&c.segmentation, Part::Object), 1.0, "the plate stays");
    assert_eq!(s.kept(&c.segmentation, Part::Clutter), 1.0, "the large rival stays");
    assert_eq!(c.unsure, Some(Unsure::CloseCall), "a large second piece is noted");
}

#[test]
fn clicks_on_a_plate_pass_win_over_the_clutter_rule() {
    // With seeds the rule never runs ([`checked`] calls it only without clicks), so the user's
    // keep and exclude clicks win as before.
    let s = plate_with_block([95.0, 105.0], [-5.0, 5.0], [0.0, 10.0]);
    let block = Vec3::new(100.0, 0.0, 10.0);
    let on_plate = Vec3::new(0.0, 15.0, 3.0);
    // An exclude click on the loose block: only it goes.
    for keep in [Vec::new(), vec![on_plate]] {
        let c = check(&s, Some(&Seeds { positive: keep, negative: vec![block] }));
        assert_eq!(s.kept(&c.segmentation, Part::Object), 1.0, "the plate stays");
        assert_eq!(s.kept(&c.segmentation, Part::Clutter), 0.0, "the clicked block goes");
    }
}
