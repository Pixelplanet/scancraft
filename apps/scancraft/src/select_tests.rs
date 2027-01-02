//! Tests for the Select Points geometry (`crate::select`) on the synthetic scenes
//! (`crates/scancraft-synth`), which knows the label of every point (0 part, 1 sticker,
//! 2 table or clutter, 3 stray).

use glam::{Mat4, Vec3};
use scancraft_synth::app_pipeline::{self, PassData};
use scancraft_synth::scenes::{self, Options};

use crate::select::*;

/// A camera like the app's (`scancraft_render::Camera` with the default free view): perspective
/// over `rect` (left, top, width, height in points), looking from `eye` at `target`. Its near
/// plane is the clip the geometry always had (0.001 mm), so the close-zoom cases below stay
/// testable; a test that wants the app's planes sets `near`/`far` itself (the app fills them
/// from its camera).
fn view(eye: Vec3, target: Vec3, up: Vec3, rect: [f32; 4], fov_y_deg: f32) -> View {
    let proj = Mat4::perspective_rh(fov_y_deg.to_radians(), rect[2] / rect[3], 1.0, 10000.0);
    View {
        vp: proj * Mat4::look_at_rh(eye, target, up),
        rect,
        scale: 2.0 * (fov_y_deg.to_radians() * 0.5).tan() / rect[3],
        near: 1e-3,
        far: 10000.0,
    }
}

/// The first pass of the scene `name`, scanned in memory.
fn pass(name: &str) -> PassData {
    let scene = scenes::build(name, &Options::default()).unwrap_or_else(|| panic!("scene {name}"));
    app_pipeline::scan_in_memory(&scene).into_iter().next().expect("a pass")
}

fn positions(p: &PassData) -> Vec<Vec3> {
    p.points.iter().map(|q| Vec3::from(q.position)).collect()
}

fn normals(p: &PassData) -> Vec<Vec3> {
    p.points.iter().map(|q| Vec3::from(q.normal)).collect()
}

#[test]
fn brush_over_specks_before_a_wall_takes_the_specks_and_not_the_wall() {
    // flat_laser_strays: the laser strays (label 3) lie 0.35-1.14 mm below the plate's top face
    // (label 0, z ~ 0). A camera inside the plate — between the table top (z ~ -4) and the
    // strays, so the table and the bottom face are behind it — looks up: the strays are the
    // speck cloud in front, the top face is the wall behind them.
    let p = pass("flat_laser_strays");
    let labels = p.labels.as_ref().expect("labels");
    let pts = positions(&p);
    let nrm = normals(&p);
    // The densest stray spot: the stray with the most neighbours within 1 mm.
    let grid = NeighbourGrid::new(&pts, 1.0);
    let seed = (0..pts.len())
        .filter(|&i| labels[i] == 3)
        .max_by_key(|&i| {
            let mut n = 0;
            grid.for_each_within(&pts, pts[i], 1.0, |_| n += 1);
            n
        })
        .expect("a stray");
    let sp = pts[seed];
    let eye = Vec3::new(sp.x, sp.y, -2.5);
    let v = view(eye, Vec3::new(sp.x, sp.y, sp.z + 10.0), Vec3::Y, [0.0, 0.0, 400.0, 300.0], 45.0);
    let inputs = [FrontInput { points: &pts, normals: &nrm }];
    // (A small depth: at the default the specks and the wall right behind them are one layer.)
    let tvs = front_test(&inputs, &v, 1.0, FRONT_BASE_MM);
    let tv = &tvs[0];
    let (sx, sy, _) = v.project(sp).expect("the seed projects");
    for brush in [32.0f32, 64.0] {
        // The wall behind: top-face points under the brush.
        let wall_under: Vec<usize> = (0..pts.len())
            .filter(|&i| {
                labels[i] == 0 && {
                    let pv = tv.points[i];
                    !pv.x.is_nan() && (pv.x - sx).powi(2) + (pv.y - sy).powi(2) <= brush * brush
                }
            })
            .collect();
        if wall_under.is_empty() {
            eprintln!("brush {brush}px: no wall point under it at this seed, skipped");
            continue;
        }
        assert!(
            wall_under.iter().all(|&i| !tv.points[i].visible),
            "every wall point under the brush is hidden behind the specks (brush {brush}px, {} under)",
            wall_under.len()
        );
        let mut marks = vec![0u8; pts.len()];
        apply_circle(tv, sx, sy, brush, &mut marks, true, true);
        let stray_marked = (0..pts.len()).filter(|&i| marks[i] != 0 && labels[i] == 3).count();
        let wall_marked = wall_under.iter().filter(|&&i| marks[i] != 0).count();
        assert!(stray_marked >= 1, "the brush takes the specks (brush {brush}px)");
        assert_eq!(wall_marked, 0, "none of the wall behind them is marked at Front only (brush {brush}px)");
        // Control: Through marks the wall behind them too.
        let mut marks2 = vec![0u8; pts.len()];
        apply_circle(tv, sx, sy, brush, &mut marks2, false, true);
        let wall_through = wall_under.iter().filter(|&&i| marks2[i] != 0).count();
        assert!(wall_through >= 1, "Through marks the wall behind them (brush {brush}px)");
        eprintln!("brush {brush}px: {} specks marked, {wall_marked} of {} wall points under it marked at Front only, {wall_through} at Through", stray_marked, wall_under.len());
    }
}

#[test]
fn the_back_does_not_shine_through_the_gaps_even_zoomed_in_far() {
    // The front test grows each front point's disc over its sampling gaps (0.75 x the local
    // spacing in world mm, whatever the zoom). Behind a sheet of scattered points: the far side
    // of a 1.5 mm wall (it faces away) and a table 6 mm below (it faces the same way).
    let mut rnd = noise(7);
    let (mut pts, mut nrm) = (Vec::new(), Vec::new());
    let mut from = Vec::new();
    for (z, n) in [(0.0f32, Vec3::Z), (-1.5, Vec3::NEG_Z), (-6.0, Vec3::Z)] {
        from.push(pts.len());
        for k in 0..60 * 60 {
            let (x, y) = ((k % 60) as f32 * 0.4 - 12.0, (k / 60) as f32 * 0.4 - 12.0);
            pts.push(Vec3::new(x + 0.12 * rnd(), y + 0.12 * rnd(), z));
            nrm.push(n);
        }
    }
    let inputs = [FrontInput { points: &pts, normals: &nrm }];
    let a = pts[30 * 60 + 30];
    // View heights at the sheet: ~33, 6, 1.5 and 0.6 mm (fov 45, 300 px high).
    for eye_z in [40.0f32, 7.25, 1.8, 0.72] {
        let v = view(Vec3::new(a.x, a.y, eye_z), Vec3::new(a.x, a.y, 0.0), Vec3::Y, [0.0, 0.0, 400.0, 300.0], 45.0);
        let tv = &front_test(&inputs, &v, 1.0, LAYER_MM)[0];
        // (Away from the sheet's rim, past which the others are in plain view.)
        let shown = |r: std::ops::Range<usize>| {
            let inner: Vec<usize> = r.filter(|&i| pts[i].x.abs() < 10.0 && pts[i].y.abs() < 10.0 && !tv.points[i].x.is_nan()).collect();
            (inner.len(), inner.iter().filter(|&&i| tv.points[i].visible).count())
        };
        let (front, seen) = shown(0..from[1]);
        assert!(seen > 0 && seen == front, "the sheet itself counts at eye_z {eye_z}: {seen} of {front}");
        for (what, r) in [("the far side of the wall", from[1]..from[2]), ("the table", from[2]..pts.len())] {
            let (behind, through) = shown(r);
            assert!(behind > 0, "{what} is in the view at eye_z {eye_z}");
            // (A few at the widest gaps between the strewn points.)
            assert!(through * 200 <= behind, "{what} shines through at eye_z {eye_z}: {through} of {behind}");
        }
    }
}

#[test]
fn select_front_only_keeps_the_hidden_face_beside_a_silhouette() {
    // From far away a disc is wider than the point spacing. While discs were tilted along their
    // surface, the hidden face of a wall reached out in front of the edge that hides it: 531 to 560
    // points of this closed 40 x 2 x 40 mm wall were marked with nothing to see, and Apply deleted
    // them.
    let (mut pts, mut nrm) = (Vec::new(), Vec::new());
    for s in [1.0f32, -1.0] {
        for a in -40..=40 {
            for b in -40..=40 {
                let (a, b) = (a as f32 * 0.5, b as f32 * 0.5);
                pts.push(Vec3::new(a, s, b));
                nrm.push(Vec3::Y * s);
                if b.abs() <= 1.0 {
                    pts.extend([Vec3::new(20.0 * s, b, a), Vec3::new(a, b, 20.0 * s)]);
                    nrm.extend([Vec3::X * s, Vec3::Z * s]);
                }
            }
        }
    }
    let inputs = [FrontInput { points: &pts, normals: &nrm }];
    for (up_deg, round_deg) in [(-20.0f32, -20.0f32), (10.0, -20.0), (20.0, -20.0)] {
        let (u, r) = (up_deg.to_radians(), round_deg.to_radians());
        let eye = 1000.0 * Vec3::new(u.cos() * r.cos(), u.cos() * r.sin(), u.sin());
        let tv = &front_test(&inputs, &view(eye, Vec3::ZERO, Vec3::Z, [0.0, 0.0, 1200.0, 900.0], 45.0), 1.0, LAYER_MM)[0];
        // On a closed body a point is hidden exactly when its face looks away.
        let hidden = |i: &usize| (eye - pts[*i]).dot(nrm[*i]) < -20.0;
        let (all, marked) = (0..pts.len()).filter(hidden).fold((0, 0), |(a, m), i| (a + 1, m + tv.points[i].visible as usize));
        eprintln!("{up_deg} up, {round_deg} round: {marked} of {all} hidden points marked");
        assert!(marked * 100 <= all, "{marked} of {all} hidden points are marked at {up_deg} up, {round_deg} round");
    }
}

/// Values in -1..1, the same ones every run.
fn noise(seed: u32) -> impl FnMut() -> f32 {
    let mut state = seed;
    move || {
        state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        (state >> 8) as f32 / (1u32 << 23) as f32 - 1.0
    }
}

#[test]
fn select_front_only_takes_a_noisy_surface_through_its_whole_layer() {
    // A real pass is a few points deep: on a handheld Hybrid HD scan the skin alone was 7 % of the
    // points in view, so a stroke and Apply left the surface standing. Here a wall 5 mm thick, each
    // side a layer 2.4 mm deep whose normals are up to 35 degrees off.
    let mut rnd = noise(11);
    let (mut pts, mut nrm) = (Vec::new(), Vec::new());
    for side in [1.0f32, -1.0] {
        for _ in 0..24_000 {
            pts.push(Vec3::new(20.0 * rnd(), 20.0 * rnd(), side * 2.5 + 0.6 * (rnd() + rnd())));
            nrm.push((Vec3::Z * side + 0.5 * Vec3::new(rnd(), rnd(), 0.0)).normalize());
        }
    }
    let inputs = [FrontInput { points: &pts, normals: &nrm }];
    for (tilt, dist) in [(0.0f32, 80.0f32), (40.0, 80.0), (40.0, 200.0), (60.0, 200.0)] {
        let t = tilt.to_radians();
        let eye = Vec3::new(0.0, -t.sin(), t.cos()) * dist;
        let v = view(eye, Vec3::ZERO, Vec3::Y, [0.0, 0.0, 800.0, 600.0], 45.0);
        let tv = &front_test(&inputs, &v, 1.0, LAYER_MM)[0];
        // (Away from the rim, where the far side is in plain view.)
        let share = |r: std::ops::Range<usize>| {
            let inner: Vec<usize> = r.filter(|&i| pts[i].x.abs() < 12.0 && pts[i].y.abs() < 12.0).collect();
            inner.iter().filter(|&&i| tv.points[i].visible).count() as f32 / inner.len() as f32
        };
        let (near, far) = (share(0..24_000), share(24_000..48_000));
        eprintln!("tilt {tilt}, {dist} mm: near side {:.1} %, far side {:.2} %", near * 100.0, far * 100.0);
        assert!(near > 0.9, "one stroke takes the near side: {near} at {tilt} degrees, {dist} mm");
        // (A few show through the gaps of points strewn at random.)
        assert!(far < 0.005, "the far side stays: {far} at {tilt} degrees, {dist} mm");
    }
}

/// The closest point of a real scan is often a loose speck over the surface that faces anywhere. It
/// must not keep the surface under it from being marked (seen on a handheld scan: a stroke left a
/// fifth of the desk standing), and the sheet that faces away right under the layer stays hidden.
#[test]
fn select_front_only_takes_the_layer_under_loose_specks() {
    let mut r = noise(7);
    let (mut points, mut normals, mut kind) = (vec![], vec![], vec![]);
    for i in 0..=80 {
        for j in 0..=80 {
            let (x, y) = (i as f32 * 0.5 - 20.0, j as f32 * 0.5 - 20.0);
            for z in [0.0f32, -1.0, -2.0] {
                points.push(Vec3::new(x + 0.2 * r(), y + 0.2 * r(), z));
                normals.push(Vec3::new(0.15 * r(), 0.15 * r(), 1.0).normalize());
                kind.push(0);
            }
            points.push(Vec3::new(x, y, -3.0));
            normals.push(-Vec3::Z);
            kind.push(1);
            if (i * 7 + j * 3) % 33 == 0 {
                points.push(Vec3::new(x, y, 1.0 + 0.5 * r()));
                normals.push(Vec3::new(r(), r(), r()).normalize_or(Vec3::X));
                kind.push(2);
            }
        }
    }
    for (distance, up_deg) in [(400.0f32, 60.0f32), (400.0, 45.0), (150.0, 45.0)] {
        let e = up_deg.to_radians();
        let eye = Vec3::new(0.0, -distance * e.cos(), distance * e.sin());
        let v = view(eye, Vec3::ZERO, Vec3::Z, [0.0, 0.0, 1200.0, 900.0], 45.0);
        let seen = &front_test(&[FrontInput { points: &points, normals: &normals }], &v, 1.0, LAYER_MM)[0].points;
        let share = |k: i32| {
            let of: Vec<usize> = (0..points.len()).filter(|&i| kind[i] == k && !seen[i].x.is_nan()).collect();
            of.iter().filter(|&&i| seen[i].visible).count() as f32 / of.len() as f32
        };
        println!("{distance} mm, {up_deg} deg up: layer {:.3}, far side {:.3}, specks {:.3}", share(0), share(1), share(2));
        // (67-73 % with the closest point alone as the judge.)
        assert!(share(0) >= 0.92, "the layer under the specks is marked: {:.3} from {distance} mm, {up_deg} degrees up", share(0));
        assert!(share(1) <= 0.10, "the sheet facing away under it stays hidden: {:.3}", share(1));
    }
}

/// The deck behind a pin or a thin wall is hidden, though the same deck shows right beside it (review
/// finding: seen from 45 degrees up, all of it behind a 2 mm pin was marked, and deleted unseen).
#[test]
fn select_front_only_leaves_the_deck_behind_pins_and_walls() {
    for (name, h) in [("pin 2 x 2 x 10 mm", Vec3::new(1.0, 1.0, 5.0)), ("pin 2 x 2 x 4 mm", Vec3::new(1.0, 1.0, 2.0)), ("rib 2 x 4 mm", Vec3::new(20.0, 1.0, 2.0)), ("wall 1 x 8 mm", Vec3::new(20.0, 0.5, 4.0)), ("wall 2 x 8 mm", Vec3::new(20.0, 1.0, 4.0)), ("box 10 mm", Vec3::splat(5.0))] {
        let (mut points, mut normals) = (vec![], vec![]);
        for i in 0..=120 {
            for j in 0..=160 {
                let p = Vec3::new(i as f32 * 0.5 - 30.0, j as f32 * 0.5 - 30.0, 0.0);
                if p.x.abs() > h.x || p.y.abs() > h.y {
                    points.push(p);
                    normals.push(Vec3::Z);
                }
            }
        }
        let deck = points.len();
        // Its four sides and its top.
        for (axis, side) in [(0, 1.0f32), (0, -1.0), (1, 1.0), (1, -1.0), (2, 1.0)] {
            let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
            let (a, b) = ((h[u] * 4.0) as i32, (h[v] * 4.0) as i32);
            for i in 0..=a {
                for j in 0..=b {
                    let (mut p, mut n) = (Vec3::Z * h.z, Vec3::ZERO);
                    p[axis] += side * h[axis];
                    p[u] += h[u] * (2.0 * i as f32 / a as f32 - 1.0);
                    p[v] += h[v] * (2.0 * j as f32 / b as f32 - 1.0);
                    n[axis] = side;
                    points.push(p);
                    normals.push(n);
                }
            }
        }
        // Hidden: the straight way to the eye goes through it.
        let through = |p: Vec3, eye: Vec3| {
            let (o, d) = (p - Vec3::Z * h.z, eye - p);
            let (mut from, mut to) = (0.0f32, 1.0f32);
            for k in 0..3 {
                let (a, b) = ((-h[k] - o[k]) / d[k], (h[k] - o[k]) / d[k]);
                from = from.max(a.min(b));
                to = to.min(a.max(b));
            }
            from < to
        };
        let (mut hidden, mut marked, mut far, mut seen, mut lost) = (0, 0, 0, 0, 0);
        for distance in [150.0f32, 300.0, 600.0] {
            for (up, turn) in [(25.0f32, -89.0f32), (45.0, -89.0), (65.0, -89.0), (25.0, -60.0), (45.0, -60.0), (65.0, -60.0)] {
                let (e, a) = (up.to_radians(), turn.to_radians());
                let eye = distance * Vec3::new(e.cos() * a.cos(), e.cos() * a.sin(), e.sin());
                let v = view(eye, Vec3::new(0.0, 5.0, 0.0), Vec3::Z, [0.0, 0.0, 1200.0, 900.0], 45.0);
                let points_seen = &front_test(&[FrontInput { points: &points, normals: &normals }], &v, 1.0, LAYER_MM)[0].points;
                for (p, q) in points[..deck].iter().zip(points_seen).filter(|(_, q)| !q.x.is_nan()) {
                    if through(*p, eye) {
                        hidden += 1;
                        marked += usize::from(q.visible);
                        far += usize::from(q.visible && p.y - h.y > 3.0);
                    } else {
                        seen += 1;
                        lost += usize::from(!q.visible);
                    }
                }
            }
        }
        let of = |n: usize, all: usize| 100.0 * n as f32 / all as f32;
        println!("{name}: {hidden} hidden, marked {:.1} %, more than 3 mm behind it {:.1} %; seen but not marked {:.1} %", of(marked, hidden), of(far, hidden), of(lost, seen));
        assert!(of(marked, hidden) <= 8.0 && of(far, hidden) <= 2.0, "{name}: hidden deck marked {:.1} %, far behind {:.1} %", of(marked, hidden), of(far, hidden));
        assert!(of(lost, seen) <= 4.0, "{name}: the deck in sight is marked ({:.1} % not)", of(lost, seen));
    }
}

#[test]
fn the_back_of_a_cup_is_not_marked_from_the_front() {
    // cup_rim_partial from a horizontal camera at mid height: the outer back wall is behind the
    // front wall. Front only marks no hidden point and almost none of the back wall (what is
    // marked shows through holes of the partial scan); Through marks all of it.
    let p = pass("cup_rim_partial");
    let labels = p.labels.as_ref().expect("labels");
    let pts = positions(&p);
    let nrm = normals(&p);
    let eye = Vec3::new(0.0, -150.0, 15.0);
    let v = view(eye, Vec3::new(0.0, 0.0, 15.0), Vec3::Z, [0.0, 0.0, 800.0, 600.0], 45.0);
    let inputs = [FrontInput { points: &pts, normals: &nrm }];
    let tvs = front_test(&inputs, &v, 1.0, LAYER_MM);
    let tv = &tvs[0];
    let mut mask = ScreenMask::new(&v);
    mask.rectangle(0.0, 0.0, 800.0, 600.0);
    // The back outer wall below the rim, and the front outer wall (the control).
    let back: Vec<usize> = (0..pts.len()).filter(|&i| labels[i] == 0 && pts[i].y > 10.0 && pts[i].z < 25.0).collect();
    let front: Vec<usize> = (0..pts.len()).filter(|&i| labels[i] == 0 && pts[i].y < -10.0 && pts[i].z < 25.0).collect();
    assert!(back.len() > 15000 && front.len() > 15000, "both walls are scanned (back {}, front {})", back.len(), front.len());
    let back_visible = back.iter().filter(|&&i| tv.points[i].visible).count();
    assert!(back_visible * 50 < back.len(), "at most 2 % of the back wall is visible from the front ({back_visible} of {})", back.len());
    let mut marks = vec![0u8; pts.len()];
    apply_mask(tv, &mask, &mut marks, true, true);
    assert!(
        (0..pts.len()).all(|i| marks[i] == 0 || tv.points[i].visible),
        "Front only never marks a hidden point"
    );
    let back_marked = back.iter().filter(|&&i| marks[i] != 0).count();
    assert!(back_marked * 50 < back.len(), "almost none of the back wall is marked at Front only ({back_marked} of {})", back.len());
    let front_marked = front.iter().filter(|&&i| marks[i] != 0).count();
    assert!(front_marked >= 1000, "the front wall is marked ({front_marked} of {})", front.len());
    // Control: Through marks the whole back wall.
    let mut marks2 = vec![0u8; pts.len()];
    apply_mask(tv, &mask, &mut marks2, false, true);
    assert_eq!(
        back.iter().filter(|&&i| marks2[i] != 0).count(),
        back.len(),
        "Through marks the whole back wall"
    );
    eprintln!("cup: back wall {} points, {back_visible} visible, {back_marked} marked at Front only, all {} at Through; front wall {front_marked} of {} marked", back.len(), back.len(), front.len());
}

#[test]
fn piece_takes_the_marker_block_and_not_the_part_beside_it() {
    // cut_join_table: a marker block on the table beside the part. Piece (links within 1.5 mm,
    // the table itself excluded) takes the block and not the part across the gap — at the
    // scene's own 6 mm and at 3 mm (the block moved closer), and without the table exclusion it
    // would flood the whole scene.
    for gap_mm in [6.0f64, 3.0] {
        let mut scene = scenes::build("cut_join_table", &Options::default()).expect("the scene");
        if gap_mm < 6.0 {
            // Move the marker block and its foam pad closer to the part (their centres sit at
            // x = 12, y = -30): towards the part's wall at y = -20, so the gap becomes 3 mm.
            let dy = 6.0 - gap_mm;
            let mut moved = 0;
            if let Some(scancraft_synth::sdf::Shape::Union { parts }) = scene.passes[0].table.as_mut() {
                for part in parts.iter_mut() {
                    if let scancraft_synth::sdf::Shape::Box { center, .. } = part {
                        if (center[0] - 12.0).abs() < 0.01 && (center[1] + 30.0).abs() < 0.01 {
                            center[1] += dy;
                            moved += 1;
                        }
                    }
                }
            }
            assert_eq!(moved, 2, "the foam pad and the block move (gap {gap_mm} mm)");
        }
        let p = app_pipeline::scan_in_memory(&scene).into_iter().next().expect("a pass");
        let labels = p.labels.as_ref().expect("labels");
        let pts = positions(&p);
        let nrm = normals(&p);
        // A block-top point (the block spans x 6..18, y -34..-26 at gap 6, z 3..15).
        let seed = (0..pts.len())
            .find(|&i| labels[i] == 2 && pts[i].z > 14.0 && pts[i].x > 6.0 && pts[i].x < 18.0 && pts[i].y < -22.0 && pts[i].y > -36.0)
            .expect("a block-top point");
        let table = scancraft_fusion::find_table(&pts, Some(&nrm), &scancraft_fusion::SegmentConfig::default(), Some(Vec3::Z));
        assert!(table.is_some(), "the table is found (gap {gap_mm} mm)");
        let member: Vec<bool> = match &table {
            Some(t) => pts.iter().map(|q| t.plane.height_of(*q) >= 0.5).collect(),
            None => vec![true; pts.len()],
        };
        let grid = NeighbourGrid::new(&pts, LINK_MM);
        let piece = connected_piece(&pts, &member, seed, LINK_MM, &grid);
        assert!(piece.len() >= 200, "the piece has points (gap {gap_mm} mm: {})", piece.len());
        assert!(
            piece.iter().all(|&i| labels[i as usize] == 2),
            "the piece is all block and table clutter, no part point (gap {gap_mm} mm)"
        );
        // The part beside it (label 0) is not taken, and the piece stays in the block's region.
        let (mut lo, mut hi) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
        for &i in &piece {
            lo = lo.min(pts[i as usize]);
            hi = hi.max(pts[i as usize]);
        }
        assert!(lo.x > 3.0 && hi.x < 21.0 && lo.y > -37.0 && hi.y < -21.0 && lo.z > -0.5 && hi.z < 17.0, "the piece stays at the block (gap {gap_mm} mm): {lo:?} .. {hi:?}");
        // Without the table exclusion the same click floods the scene (why the exclusion exists).
        let all = vec![true; pts.len()];
        let flooded = connected_piece(&pts, &all, seed, LINK_MM, &grid);
        assert!(flooded.len() > 50000 && flooded.iter().any(|&i| labels[i as usize] == 0), "without the table exclusion the piece floods (gap {gap_mm} mm: {} points)", flooded.len());
        eprintln!("gap {gap_mm} mm: piece {} points (all label 2), bbox {lo:?} .. {hi:?}; without the table exclusion {} points", piece.len(), flooded.len());
    }
}

// ---------------------------------------------------------------------------------------------
// The tool in the app.

use std::sync::Arc;
use std::time::{Duration, Instant};

use scancraft_core::Point3D;

use crate::app::{ScanCraftApp, StartConnection};
use crate::isolation;
use crate::model::{CloudLayer, ScanPass, Stage, Tool};
use crate::project::{AlignState, PassMeta};

const RECT: [f32; 4] = [0.0, 0.0, 1600.0, 1000.0];

/// An app with the scene's first pass as an imported pass (all points kept), on the Clean stage.
fn app_with_scene(name: &str) -> (ScanCraftApp, PassData) {
    let p = pass(name);
    let rt = Arc::new(tokio::runtime::Runtime::new().unwrap());
    let mut app = ScanCraftApp::new(rt, StartConnection::None, None);
    let transform = app_pipeline::to_transform(&p.pass_to_part);
    let mut meta = PassMeta::imported(format!("{}.ply", p.name));
    meta.transform = transform;
    meta.alignment = AlignState::Reference;
    let edit = Arc::new(scancraft_core::PointCloud::from_points(p.points.clone()));
    app.passes.push(ScanPass {
        id: 1,
        name: p.name.clone(),
        layer: CloudLayer::new(scancraft_core::PointCloud::from_points(crate::project::place(p.points.clone(), &transform)), 1 << 40),
        frames: 0,
        tracker: Arc::new(std::sync::Mutex::new(scancraft_slam::Tracker::new())),
        keyframes: Vec::new(),
        meta,
        tinted: None,
        mask: isolation::cache_for(None, false),
        surface: Some(Arc::new(scancraft_core::PointCloud::from_points(p.points.clone()))),
        edit: Some(edit),
        rgb_keyframes: Vec::new(),
        markers: Vec::new(),
    });
    app.stage = Stage::Clean;
    (app, p)
}

/// Opens Select Points, sets the camera and waits for the view cache.
fn open_select(app: &mut ScanCraftApp, eye: Vec3, target: Vec3) {
    app.open_tool(Tool::SelectPoints);
    assert_eq!(app.tool, Some(Tool::SelectPoints), "the tool opens: {:?}", app.tool_blocked(Tool::SelectPoints));
    app.camera.eye = eye;
    app.camera.target = target;
    app.camera.up = Vec3::Z;
    assert!(app.wait_for_select_cache(RECT, Duration::from_secs(60)), "the view cache builds");
}

/// Runs the app's jobs until none is busy (apply results).
fn run_jobs(app: &mut ScanCraftApp) {
    let t0 = Instant::now();
    while app.busy.is_some() && t0.elapsed() < Duration::from_secs(120) {
        app.poll_jobs();
        std::thread::sleep(Duration::from_millis(10));
    }
    assert!(app.busy.is_none(), "the job finishes");
}

/// The screen position of a project-frame point under the app's camera.
fn screen_of(app: &ScanCraftApp, p: Vec3) -> [f32; 2] {
    let view = app.select_view(RECT);
    let (x, y, _) = view.project(p).expect("in front of the camera");
    [x, y]
}

/// The screen position of a pass-frame point, placed the way the pass is placed.
fn screen_of_pass(app: &ScanCraftApp, p: &PassData, q: Vec3) -> [f32; 2] {
    let transform = app_pipeline::to_transform(&p.pass_to_part);
    let placed = crate::project::place(vec![Point3D { position: q.to_array(), ..Point3D::default() }], &transform);
    screen_of(app, Vec3::from(placed[0].position))
}

#[test]
fn select_marks_and_apply_deletes_exactly_the_marked() {
    let (mut app, p) = app_with_scene("cut_join_table");
    let labels = p.labels.as_ref().expect("labels");
    let before = app.passes[0].layer.len();
    // Look at the part from the front; the speckle box beside its +X wall is clutter (label 2).
    open_select(&mut app, Vec3::new(0.0, -260.0, 120.0), Vec3::new(0.0, 0.0, 10.0));
    let speckle = Vec3::new(36.5, 0.0, 2.5);
    let at = screen_of_pass(&app, &p, speckle);
    {
        let s = app.select.as_mut().unwrap();
        s.brush_px = 12.0;
    }
    app.select_begin_drag(at, false);
    app.select_end_drag();
    let marked = app.select.as_ref().unwrap().marked();
    assert!(marked > 0, "the brush marks points");
    // The marked points are the clutter round the speckle, not the part wall 5 mm away.
    let (marked_labels, marks) = {
        let s = app.select.as_ref().unwrap();
        let marks = (*s.marks[0].marks).clone();
        let marked_labels: Vec<u8> = (0..marks.len()).filter(|&i| marks[i] != 0).map(|i| labels[i]).collect();
        (marked_labels, marks)
    };
    assert!(marked_labels.iter().all(|l| *l == 2), "only clutter is marked, labels: {:?}", &marked_labels[..marked_labels.len().min(20)]);
    // The preview counts them.
    assert!(app.wait_for_proposal(Duration::from_secs(60)), "the preview is counted");
    let summary = app.proposal_summary(Tool::SelectPoints).expect("a summary");
    assert!(summary.starts_with("Deletes "), "summary: {summary}");
    // Apply deletes exactly the marked points, as one undo step.
    app.apply_select();
    run_jobs(&mut app);
    let after = app.passes[0].layer.len();
    assert_eq!(before - after, marked, "exactly the marked points go ({before} -> {after}, marked {marked})");
    assert!(!app.passes[0].meta.object_set, "deleting specks does not set the object");
    // The kept points are bit for bit the old ones in their order.
    let kept_old: Vec<Point3D> = p.points.iter().zip(labels).zip(marks.iter()).filter(|((_, _), m)| **m == 0).map(|((q, _), _)| *q).collect();
    let edit = app.passes[0].edit.as_ref().expect("the cleaned surface");
    let kept_new: Vec<Point3D> = edit.points.clone();
    assert_eq!(kept_new.len(), kept_old.len());
    for (a, b) in kept_new.iter().zip(kept_old.iter()) {
        assert_eq!(a.position, b.position);
        assert_eq!(a.normal, b.normal);
        assert_eq!(a.color, b.color);
        assert_eq!(a.confidence, b.confidence);
    }
}

#[test]
fn select_everything_else_sets_the_object() {
    let (mut app, p) = app_with_scene("cut_join_table");
    let before = app.passes[0].layer.len();
    open_select(&mut app, Vec3::new(0.0, -260.0, 120.0), Vec3::new(0.0, 0.0, 10.0));
    // Mark a few points on the part's top, then delete everything else.
    let at = screen_of_pass(&app, &p, Vec3::new(0.0, 0.0, 30.0));
    {
        let s = app.select.as_mut().unwrap();
        s.brush_px = 30.0;
        s.goes = crate::removal::Goes::EverythingElse;
    }
    app.select_begin_drag(at, false);
    app.select_end_drag();
    let marked = app.select.as_ref().unwrap().marked();
    assert!(marked > 0 && marked < before, "some points marked ({marked} of {before})");
    app.apply_select();
    run_jobs(&mut app);
    assert_eq!(app.passes[0].layer.len(), marked, "only the marked points stay");
    assert!(app.passes[0].meta.object_set, "Everything else sets the object");
    let _ = p;
}

#[test]
fn select_refuses_when_nothing_would_be_left() {
    let (mut app, _) = app_with_scene("cut_join_table");
    open_select(&mut app, Vec3::new(0.0, -260.0, 120.0), Vec3::new(0.0, 0.0, 10.0));
    // Mark every point (invert from empty), then Apply: the pass would be empty.
    app.select_invert();
    assert!(app.select.as_ref().unwrap().marked() > 0);
    app.apply_select();
    run_jobs(&mut app);
    assert!(app.status.contains("Nothing would be left"), "refused with a plain reason: {}", app.status);
    assert!(app.passes[0].layer.len() > 0, "the pass is untouched");
}

/// Clicks the real ribbon button headlessly: draws the ribbon, reads the button's rect from
/// egui's widget memory, then sends press and release over it.
fn click_ribbon_button(app: &mut ScanCraftApp, ctx: &egui::Context, id: &str) {
    let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1600.0, 1000.0));
    let card = egui::Rect::from_min_size(egui::pos2(100.0, 4.0), egui::vec2(1400.0, 120.0));
    let mut base = egui::Id::new("unset");
    let frame = |app: &mut ScanCraftApp, events: Vec<egui::Event>, base: &mut egui::Id| {
        let input = egui::RawInput { screen_rect: Some(screen), events, ..Default::default() };
        let _ = crate::test_frame::run_ui(ctx, input, |ui| {
            *base = ui.id();
            crate::ui_shell::ribbon(app, ui, card);
        });
    };
    frame(app, Vec::new(), &mut base);
    let at = ctx
        .read_response(base.with(("ribbon_cmd", id)))
        .map(|r| r.rect.center())
        .unwrap_or_else(|| panic!("the ribbon button {id} is drawn"));
    let click = |pressed: bool| egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
    frame(app, vec![egui::Event::PointerMoved(at), click(true)], &mut base);
    frame(app, vec![click(false)], &mut base);
}

#[test]
fn the_ribbon_button_opens_the_tool_and_a_second_click_closes_it() {
    // Review finding 1: the ribbon added the "select" button, but the command match in `ribbon`
    // had no arm for its id, so the click fell through to `_ => {}` and did nothing. The fix is
    // a toggle arm (like Plane Cut's); this clicks the real button, not `open_tool`.
    let (mut app, _p) = app_with_scene("cut_join_table");
    let ctx = egui::Context::default();
    scancraft_ui::fonts::install(&ctx);
    assert_eq!(app.tool, None);
    click_ribbon_button(&mut app, &ctx, "select");
    assert_eq!(app.tool, Some(Tool::SelectPoints), "the ribbon button opens Select Points");
    assert!(app.select.is_some(), "the tool's state exists");
    // A second click closes the card (a toggle). Reopening over open marks would start them
    // empty again, which is why the arm toggles instead of calling open_tool unconditionally.
    click_ribbon_button(&mut app, &ctx, "select");
    assert_eq!(app.tool, None, "the second click closes the card");
    assert!(app.select.is_none(), "closing drops the marks, as leaving the tool does");
    // Control: another Clean button still works through the same path.
    click_ribbon_button(&mut app, &ctx, "crop");
    assert_eq!(app.tool, Some(Tool::Crop), "the Crop Box button opens its tool");
}

#[test]
fn select_undo_stroke_takes_back_the_last_stroke() {
    let (mut app, p) = app_with_scene("cut_join_table");
    open_select(&mut app, Vec3::new(0.0, -260.0, 120.0), Vec3::new(0.0, 0.0, 10.0));
    let at = screen_of_pass(&app, &p, Vec3::new(0.0, 0.0, 30.0));
    app.select_begin_drag(at, false);
    app.select_end_drag();
    let marked = app.select.as_ref().unwrap().marked();
    assert!(marked > 0);
    assert!(app.select_undo_stroke(), "the stroke comes back");
    assert_eq!(app.select.as_ref().unwrap().marked(), 0, "the marks are gone");
    // With no strokes left, Ctrl+Z works as before (the app's own Undo).
    app.undo_or_stroke();
    assert_eq!(app.select.as_ref().unwrap().marked(), 0);
}

#[test]
fn select_marks_survive_a_camera_turn_and_go_with_the_shown_passes() {
    let (mut app, p) = app_with_scene("cut_join_table");
    open_select(&mut app, Vec3::new(0.0, -260.0, 120.0), Vec3::new(0.0, 0.0, 10.0));
    let at = screen_of_pass(&app, &p, Vec3::new(0.0, 0.0, 30.0));
    app.select_begin_drag(at, false);
    app.select_end_drag();
    let marked = app.select.as_ref().unwrap().marked();
    assert!(marked > 0);
    // Turn the view: the cache is rebuilt, the marks stay.
    app.camera.eye = Vec3::new(200.0, -200.0, 160.0);
    assert!(app.wait_for_select_cache(RECT, Duration::from_secs(60)), "the cache rebuilds");
    assert_eq!(app.select.as_ref().unwrap().marked(), marked, "the marks survive the turn");
    // Hide the pass: the shown targets change, the marks go.
    app.passes[0].layer.visible = false;
    app.update_select(RECT);
    assert_eq!(app.select.as_ref().unwrap().marked(), 0, "the marks go when the shown passes change");
}

#[test]
fn select_depth_refreshes_the_view_and_leaves_what_lies_deeper() {
    // Laser strays 0.35 to 1.14 mm under the plate's top face, seen from above.
    let (mut app, p) = app_with_scene("flat_laser_strays");
    open_select(&mut app, Vec3::new(0.0, -20.0, 300.0), Vec3::ZERO);
    let labels = p.labels.as_ref().expect("labels");
    let strays = |app: &ScanCraftApp| {
        let cache = app.select.as_ref().unwrap().cache.clone().expect("a view");
        let seen = &cache.views[0].1.points;
        assert_eq!(seen.len(), labels.len(), "the pass's own points, in order");
        (0..labels.len()).filter(|&i| labels[i] == 3 && seen[i].visible).count()
    };
    let default = strays(&app);
    app.select.as_mut().unwrap().depth_mm = *LAYER_RANGE_MM.start();
    assert!(!app.select_ready(), "strokes wait for the view at the new depth");
    assert!(app.wait_for_select_cache(RECT, Duration::from_secs(60)), "the view is rebuilt");
    let low = strays(&app);
    eprintln!("strays a stroke takes: {default} at the default depth, {low} at the lowest");
    assert!(default > 0 && low * 5 < default, "a low depth leaves what lies under the surface: {low} of {default}");
}

#[test]
fn select_lasso_marks_in_a_background_job() {
    let (mut app, p) = app_with_scene("cut_join_table");
    open_select(&mut app, Vec3::new(0.0, -260.0, 120.0), Vec3::new(0.0, 0.0, 10.0));
    {
        let s = app.select.as_mut().unwrap();
        s.mode = crate::app_select::MarkMode::Lasso;
    }
    // A circular lasso round the part's top centre, drawn as a drag.
    let c = screen_of_pass(&app, &p, Vec3::new(0.0, 0.0, 30.0));
    let r = 40.0f32;
    app.select_begin_drag([c[0] + r, c[1]], false);
    for i in 1..16 {
        let a = i as f32 / 16.0 * std::f32::consts::TAU;
        app.select_drag_to([c[0] + r * a.cos(), c[1] + r * a.sin()]);
    }
    app.select_end_drag();
    assert!(app.select.as_ref().unwrap().stroke_job.is_some(), "the lasso runs as a background job");
    assert!(app.wait_for_select_stroke(RECT, Duration::from_secs(60)), "the job finishes");
    let marked = app.select.as_ref().unwrap().marked();
    assert!(marked > 0, "the lasso marks points");
    assert_eq!(app.select.as_ref().unwrap().strokes.len(), 1, "one undo step");
    assert!(app.select_undo_stroke(), "the stroke comes back");
    assert_eq!(app.select.as_ref().unwrap().marked(), 0, "undo takes the lasso back");
}

/// A wavy sheet of `n` points (~even spacing), for the speed measurements.
fn sheet(n: usize) -> (Vec<Vec3>, Vec<Vec3>) {
    let nx = (n as f32 * 4.0 / 3.0).sqrt() as usize;
    let ny = n / nx;
    let mut pts = Vec::with_capacity(nx * ny);
    let mut nrm = Vec::with_capacity(nx * ny);
    for j in 0..ny {
        for i in 0..nx {
            let x = -200.0 + 400.0 * i as f32 / nx.max(1) as f32;
            let y = -150.0 + 300.0 * j as f32 / ny.max(1) as f32;
            let z = 5.0 * (x / 50.0).sin() * (y / 40.0).cos();
            // The normal of z = 5 sin(x/50) cos(y/40).
            let dzdx = 5.0 / 50.0 * (x / 50.0).cos() * (y / 40.0).cos();
            let dzdy = -5.0 / 40.0 * (x / 50.0).sin() * (y / 40.0).sin();
            pts.push(Vec3::new(x, y, z));
            nrm.push(Vec3::new(-dzdx, -dzdy, 1.0).normalize());
        }
    }
    (pts, nrm)
}

#[test]
#[ignore]
fn experiment_speed() {
    // Speed and mark correctness on synthetic sheets; the machine is named in the report.
    let rect = [0.0, 0.0, 1600.0, 1000.0];
    let v = view(Vec3::new(0.0, -300.0, 200.0), Vec3::ZERO, Vec3::Z, rect, 45.0);
    for n in [2_000_000usize, 5_000_000, 6_000_000] {
        let (pts, nrm) = sheet(n);
        let n = pts.len();
        let inputs = [FrontInput { points: &pts, normals: &nrm }];
        let t0 = Instant::now();
        let tvs = front_test(&inputs, &v, 1.0, LAYER_MM);
        let build_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let tv = &tvs[0];
        // A brush dab at the centre (front only, as the tool defaults).
        let mut marks = vec![0u8; n];
        let t0 = Instant::now();
        let ch = apply_circle(tv, 800.0, 500.0, 20.0, &mut marks, true, true);
        let dab_ms = t0.elapsed().as_secs_f64() * 1000.0;
        // A lasso: a 32-point polygon round the centre.
        let path: Vec<[f32; 2]> = (0..32).map(|i| {
            let a = i as f32 / 32.0 * std::f32::consts::TAU;
            [800.0 + 300.0 * a.cos(), 500.0 + 300.0 * a.sin()]
        }).collect();
        let mut mask = ScreenMask::new(&v);
        mask.polygon(&path);
        let mut marks2 = vec![0u8; n];
        let t0 = Instant::now();
        let ch2 = apply_mask(tv, &mask, &mut marks2, true, true);
        let lasso_ms = t0.elapsed().as_secs_f64() * 1000.0;
        eprintln!("n={n}: front_test {build_ms:.0} ms, brush dab {dab_ms:.1} ms (marked {}), lasso {lasso_ms:.0} ms (marked {})", ch.marked.len(), ch2.marked.len());
        // Mark correctness at this size (Through, so only the projection decides): the dab marks
        // exactly the points whose projection falls in the circle, index for index.
        let mut expected = vec![0u8; n];
        for (i, p) in pts.iter().enumerate() {
            if let Some((x, y, _)) = v.project(*p) {
                if v.inside(x, y) && (x - 800.0).powi(2) + (y - 500.0).powi(2) <= 20.0 * 20.0 {
                    expected[i] = 1;
                }
            }
        }
        let mut marks3 = vec![0u8; n];
        apply_circle(tv, 800.0, 500.0, 20.0, &mut marks3, false, true);
        let wrong = marks3.iter().zip(&expected).filter(|(a, b)| *a != *b).count();
        eprintln!("   correctness at n={n}: {wrong} points marked differently than the direct projection (Through)");
        assert_eq!(wrong, 0, "the marks land on the right points at n={n}");
    }
}

// ---------------------------------------------------------------------------------------------
// Review findings (docs/reports/2026-12-28-select-points.md, "After the review").

/// A flat plate of points in the XZ plane at `y`, facing -Y (towards a camera on the -Y side),
/// sampled on `pitch` over x in [x0, x1], z in [z0, z1].
fn plate(x0: f32, x1: f32, z0: f32, z1: f32, y: f32, pitch: f32) -> (Vec<Vec3>, Vec<Vec3>) {
    let mut pts = Vec::new();
    let mut nrm = Vec::new();
    let nx = ((x1 - x0) / pitch).ceil() as usize + 1;
    let nz = ((z1 - z0) / pitch).ceil() as usize + 1;
    for iz in 0..nz {
        for ix in 0..nx {
            pts.push(Vec3::new(x0 + ix as f32 * pitch, y, z0 + iz as f32 * pitch));
            nrm.push(Vec3::new(0.0, -1.0, 0.0));
        }
    }
    (pts, nrm)
}

/// A closed box centred at the origin, `w` (x) × `d` (y) × `h` (z) mm, each face sampled on
/// `pitch` with its outward normal.
fn box_cloud(w: f32, d: f32, h: f32, pitch: f32) -> (Vec<Vec3>, Vec<Vec3>) {
    let (x, y, z) = (w / 2.0, d / 2.0, h / 2.0);
    let mut pts = Vec::new();
    let mut nrm = Vec::new();
    let mut face = |n: Vec3, f: &dyn Fn(f32, f32) -> Vec3, a0: f32, a1: f32, b0: f32, b1: f32| {
        let na = ((a1 - a0) / pitch).ceil() as usize + 1;
        let nb = ((b1 - b0) / pitch).ceil() as usize + 1;
        for ib in 0..nb {
            for ia in 0..na {
                pts.push(f(a0 + ia as f32 * pitch, b0 + ib as f32 * pitch));
                nrm.push(n);
            }
        }
    };
    face(Vec3::new(0.0, -1.0, 0.0), &|a, b| Vec3::new(a, -y, b), -x, x, -z, z);
    face(Vec3::new(0.0, 1.0, 0.0), &|a, b| Vec3::new(a, y, b), -x, x, -z, z);
    face(Vec3::new(-1.0, 0.0, 0.0), &|a, b| Vec3::new(-x, a, b), -y, y, -z, z);
    face(Vec3::new(1.0, 0.0, 0.0), &|a, b| Vec3::new(x, a, b), -y, y, -z, z);
    face(Vec3::new(0.0, 0.0, -1.0), &|a, b| Vec3::new(a, b, -z), -x, x, -y, y);
    face(Vec3::new(0.0, 0.0, 1.0), &|a, b| Vec3::new(a, b, z), -x, x, -y, y);
    (pts, nrm)
}

#[test]
fn select_front_only_does_not_mark_the_hidden_sides_of_a_box_seen_head_on() {
    // Review finding 2: the tolerance's gradient term was capped only at 50 mm per screen point,
    // so a face seen nearly edge-on got a margin of many millimetres to centimetres and nothing in
    // front of it ever hid it — the review marked 7 / 29 / 93 % of a closed box's four hidden side
    // faces at 100 / 250 / 500 mm, invisibly red. The first fix gave back-facing and near-edge-on
    // points the base margin only; the second review showed that rule makes a tilted one-sided
    // surface hide itself, so discs now carry their tangent plane and the margin is the flat base
    // depth for every point (see the second-review tests below). What remains marked of the side
    // faces is their front edge row, which the front face shares — genuinely on the silhouette,
    // within the by-design ~0.3 mm margin.
    let (pts, nrm) = box_cloud(40.0, 30.0, 40.0, 0.5);
    let inputs = [FrontInput { points: &pts, normals: &nrm }];
    for dist in [100.0f32, 250.0, 500.0] {
        // Nearly head-on at the front face (y = -15): slightly off axis so no face is exactly
        // edge-on (an exactly edge-on face measures a zero gradient by construction and falls
        // back to a constant-depth splat). The eye stays inside the box's x and z slabs, so all
        // four side faces turn away from it.
        let eye = Vec3::new(5.0, -15.0 - dist, 3.0);
        let v = view(eye, Vec3::ZERO, Vec3::Z, [0.0, 0.0, 800.0, 600.0], 45.0);
        let tv = &front_test(&inputs, &v, 1.0, LAYER_MM)[0];
        let mut vis = [0usize; 3]; // front (normal -Y), back (+Y), sides (edge-on)
        let mut tot = [0usize; 3];
        for (i, n) in nrm.iter().enumerate() {
            let c = if n.y < -0.5 { 0 } else if n.y > 0.5 { 1 } else { 2 };
            tot[c] += 1;
            if tv.points[i].visible {
                vis[c] += 1;
            }
        }
        eprintln!("box at {dist} mm: front {}/{}, back {}/{}, sides {}/{}", vis[0], tot[0], vis[1], tot[1], vis[2], tot[2]);
        assert!(vis[0] > 100, "the front face is visible at {dist} mm ({} of {})", vis[0], tot[0]);
        assert_eq!(vis[1], 0, "the back face is hidden at {dist} mm (of {})", tot[1]);
        assert!(
            vis[2] * 20 <= tot[2],
            "at most 5 % of the hidden edge-on side faces count as front at {dist} mm ({} of {})",
            vis[2],
            tot[2]
        );
    }
}

#[test]
fn select_front_only_does_not_mark_a_fin_behind_a_plate() {
    // Review finding 2, second shape: a rib behind a plate, its faces nearly edge-on to the view.
    let (mut pts, mut nrm) = plate(-30.0, 30.0, -30.0, 30.0, 0.0, 0.5);
    let plate_n = pts.len();
    // The fin: the plane x = 0 behind the plate (y 5..15), normal -X.
    let (fin_pts, fin_nrm) = {
        let mut p = Vec::new();
        let mut n = Vec::new();
        let mut y = 5.0;
        while y <= 15.0 {
            let mut z = -10.0;
            while z <= 10.0 {
                p.push(Vec3::new(0.0, y, z));
                n.push(Vec3::new(-1.0, 0.0, 0.0));
                z += 0.5;
            }
            y += 0.5;
        }
        (p, n)
    };
    pts.extend(fin_pts);
    nrm.extend(fin_nrm);
    let inputs = [FrontInput { points: &pts, normals: &nrm }];
    // Slightly off axis, so the fin's faces are nearly (not exactly) edge-on.
    let eye = Vec3::new(7.0, -100.0, 4.0);
    let v = view(eye, Vec3::ZERO, Vec3::Z, [0.0, 0.0, 800.0, 600.0], 45.0);
    let tv = &front_test(&inputs, &v, 1.0, LAYER_MM)[0];
    let fin_visible = (plate_n..pts.len()).filter(|&i| tv.points[i].visible).count();
    let plate_visible = (0..plate_n).filter(|&i| tv.points[i].visible).count();
    assert!(plate_visible > 100, "the plate in front is visible ({plate_visible} of {plate_n})");
    assert_eq!(fin_visible, 0, "no fin point behind the plate counts as front (of {})", pts.len() - plate_n);
}

#[test]
fn select_front_only_keeps_the_back_plate_hidden_at_the_viewport_border() {
    // Review finding 8: points whose centre is off screen were not splatted, although their discs
    // reach into the view — zoomed in, the back's points near the border saw no occluder (the
    // front's points that would hide them sit just outside) and counted as front, invisibly red.
    // Off-screen points now splat when their disc reaches in (and stay unmarkable).
    //
    // Deterministic construction, so the old code fails regardless of grid phase: a front cluster
    // entirely OFF screen to the left (screen x -55..-5 at depth 7.25 mm, 0.5 mm spacing, so its
    // discs reach ~15 px into the view) and one back point ON screen at (10, 150) at depth
    // 17.25 mm, inside the cluster's discs. Old code: the cluster is never splatted, the back
    // point sees only itself and counts as front. New code: the cluster's splat (7.25 mm) lies
    // clearly in front of it (17.25 mm) and hides it.
    let eye = Vec3::new(0.0, -7.25, 0.0);
    let v = view(eye, Vec3::ZERO, Vec3::Z, [0.0, 0.0, 400.0, 300.0], 45.0);
    // Screen x of a world x at view depth d (eye on the axis, looking at the origin):
    // 200 + x * 200 / (d * tan(fov_x/2)), tan(fov_x/2) = tan(22.5°) * 400/300.
    let screen_x = |x: f32, d: f32| 200.0 + x * 200.0 / (d * 0.4142135 * (400.0 / 300.0));
    // The front cluster: x -5.1, -4.6, -4.1 (all off screen: screen x < 0), z -0.5, 0, 0.5, y = 0.
    let mut front_pts = Vec::new();
    let mut front_nrm = Vec::new();
    for x in [-5.1f32, -4.6, -4.1] {
        for z in [-0.5f32, 0.0, 0.5] {
            assert!(screen_x(x, 7.25) < 0.0, "cluster point at screen x {}", screen_x(x, 7.25));
            front_pts.push(Vec3::new(x, 0.0, z));
            front_nrm.push(Vec3::new(0.0, -1.0, 0.0));
        }
    }
    // The back point: on screen at x ~10 px, y = 10 (depth 17.25), z = 0 (screen y 150).
    let bx = (10.0f32 - 200.0) * (17.25 * 0.4142135 * (400.0 / 300.0)) / 200.0;
    let back_pts = [Vec3::new(bx, 10.0, 0.0)];
    let back_nrm = [Vec3::new(0.0, -1.0, 0.0)];
    assert!(screen_x(bx, 17.25) > 0.0 && screen_x(bx, 17.25) < 400.0, "back point on screen at {}", screen_x(bx, 17.25));
    let inputs = [
        FrontInput { points: &front_pts, normals: &front_nrm },
        FrontInput { points: &back_pts, normals: &back_nrm },
    ];
    let tvs = front_test(&inputs, &v, 1.0, LAYER_MM);
    let back = &tvs[1].points[0];
    assert!(!back.x.is_nan(), "the back point is on screen (x {})", back.x);
    assert!(
        !back.visible,
        "the off-screen cluster's discs reach in and hide the back point (visible {}, depth {})",
        back.visible, back.depth
    );
    // Control: with the cluster removed, the same back point counts as front (nothing in front).
    let inputs2 = [FrontInput { points: &back_pts, normals: &back_nrm }];
    let tvs2 = front_test(&inputs2, &v, 1.0, LAYER_MM);
    assert!(tvs2[0].points[0].visible, "without the cluster the back point is front (control)");
}

#[test]
fn select_marks_follow_their_project_tab() {
    // Review finding 3: `tool` was swapped per tab but `select` was not, so after New Project and
    // opening/closing any tool there, going back left the Select Points card open over a None
    // state: strokes did nothing and left drag was swallowed.
    let (mut app, p) = app_with_scene("cut_join_table");
    open_select(&mut app, Vec3::new(0.0, -260.0, 120.0), Vec3::new(0.0, 0.0, 10.0));
    let at = screen_of_pass(&app, &p, Vec3::new(0.0, 0.0, 30.0));
    app.select_begin_drag(at, false);
    app.select_end_drag();
    let marked = app.select.as_ref().unwrap().marked();
    assert!(marked > 0, "points are marked in the first tab");
    app.new_tab();
    assert_eq!(app.tool, None, "the new tab has no tool open");
    assert!(app.select.is_none(), "the new tab has no select state");
    app.open_tool(Tool::Crop);
    app.close_tool();
    app.switch_tab(0);
    assert_eq!(app.tool, Some(Tool::SelectPoints), "the first tab's tool comes back");
    let s = app.select.as_ref().expect("the first tab's select state comes back with it");
    assert_eq!(s.marked(), marked, "the marks are the first tab's own");
    assert!(app.wait_for_select_cache(RECT, Duration::from_secs(30)), "the card is alive: the view cache is current");
}

#[test]
fn select_a_late_stroke_job_is_dropped_when_the_shown_targets_change() {
    // Review finding 4: when the shown targets changed, the reset dropped the marks but not a
    // running stroke job; its result then landed on the new marks with the old indices (a panic
    // on the length, or wrong points), and hiding a pass brought just-cleared marks back.
    let (mut app, p) = app_with_scene("cut_join_table");
    open_select(&mut app, Vec3::new(0.0, -260.0, 120.0), Vec3::new(0.0, 0.0, 10.0));
    {
        let s = app.select.as_mut().unwrap();
        s.mode = crate::app_select::MarkMode::Piece;
    }
    let at = screen_of_pass(&app, &p, Vec3::new(0.0, 0.0, 30.0));
    app.select_click(at, false);
    assert!(app.select.as_ref().unwrap().stroke_job.is_some(), "the piece runs as a background job");
    // Hide the pass before the job lands: the targets change under it.
    app.passes[0].layer.visible = false;
    app.update_select(RECT);
    assert!(app.select.as_ref().unwrap().stroke_job.is_none(), "the running job is dropped with the old targets");
    assert_eq!(app.select.as_ref().unwrap().marked(), 0, "the marks went with the targets");
    // Show it again and let anything pending finish: no late result may land on the new marks.
    app.passes[0].layer.visible = true;
    app.update_select(RECT);
    assert!(app.wait_for_select_stroke(RECT, Duration::from_secs(60)), "nothing is pending");
    std::thread::sleep(Duration::from_millis(300));
    app.update_select(RECT);
    assert_eq!(app.select.as_ref().unwrap().marked(), 0, "no late stroke result lands on the new marks");
}

#[test]
fn select_ctrl_z_during_a_stroke_job_or_drag_does_not_undo_the_project() {
    // Review finding 5: undo_or_stroke looked only at finished strokes, so Ctrl+Z while a piece
    // job ran (no earlier stroke) undid a project step under it — the points came back and the
    // tool closed.
    let (mut app, p) = app_with_scene("cut_join_table");
    open_select(&mut app, Vec3::new(0.0, -260.0, 120.0), Vec3::new(0.0, 0.0, 10.0));
    // A project step to undo: delete a few marked points.
    let at = screen_of_pass(&app, &p, Vec3::new(36.5, 0.0, 2.5));
    {
        let s = app.select.as_mut().unwrap();
        s.brush_px = 12.0;
    }
    app.select_begin_drag(at, false);
    app.select_end_drag();
    assert!(app.select.as_ref().unwrap().marked() > 0, "points are marked");
    app.apply_select();
    run_jobs(&mut app);
    let after_apply = app.passes[0].layer.len();
    // Reopen the tool (fresh marks, no strokes) and start a piece job.
    app.open_tool(Tool::SelectPoints);
    assert!(app.wait_for_select_cache(RECT, Duration::from_secs(60)), "the cache builds");
    {
        let s = app.select.as_mut().unwrap();
        s.mode = crate::app_select::MarkMode::Piece;
    }
    let at2 = screen_of_pass(&app, &p, Vec3::new(0.0, 0.0, 30.0));
    app.select_click(at2, false);
    assert!(app.select.as_ref().unwrap().stroke_job.is_some(), "the piece job runs");
    assert!(app.select.as_ref().unwrap().strokes.is_empty(), "no finished stroke yet");
    app.undo_or_stroke();
    assert_eq!(app.passes[0].layer.len(), after_apply, "Ctrl+Z did not undo the project step");
    assert_eq!(app.tool, Some(Tool::SelectPoints), "the tool stays open");
    assert!(app.wait_for_select_stroke(RECT, Duration::from_secs(60)), "the job finishes");
    assert!(app.select.as_ref().unwrap().marked() > 0, "the piece marked points");
    // The same while a brush drag is in progress (fresh state, no finished stroke).
    app.open_tool(Tool::SelectPoints);
    assert!(app.wait_for_select_cache(RECT, Duration::from_secs(60)), "the cache builds again");
    {
        let s = app.select.as_mut().unwrap();
        s.mode = crate::app_select::MarkMode::Brush;
    }
    app.select_begin_drag(at2, false);
    assert!(app.select_dragging(), "a drag is in progress");
    assert!(app.select.as_ref().unwrap().strokes.is_empty(), "still no finished stroke");
    app.undo_or_stroke();
    assert_eq!(app.passes[0].layer.len(), after_apply, "Ctrl+Z did not undo the project during the drag");
    assert_eq!(app.tool, Some(Tool::SelectPoints), "the tool stays open during the drag");
    app.select_end_drag();
}

// ---------------------------------------------------------------- the repair plan (2026-12-31)

/// Clicks the app bar's Undo button headlessly: draws the app bar, then sends press and release
/// over the button. Its centre sits at x = 128 (the first button after the word mark, see
/// `app_bar`), y = 17 (half of `kit::APP_BAR_HEIGHT`).
fn click_app_bar_undo(app: &mut ScanCraftApp, ctx: &egui::Context) {
    let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1600.0, 1000.0));
    let at = egui::pos2(128.0, 17.0);
    let button = |pressed| egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
    let frame = |app: &mut ScanCraftApp, events: Vec<egui::Event>| {
        let input = egui::RawInput { screen_rect: Some(screen), events, focused: true, ..Default::default() };
        let _ = crate::test_frame::run_ui(ctx, input, |ui| crate::ui_shell::app_bar(app, ui));
    };
    frame(app, Vec::new());
    frame(app, vec![egui::Event::PointerMoved(at), button(true)]);
    frame(app, vec![button(false)]);
}

#[test]
fn select_the_app_bar_undo_takes_back_a_stroke_not_a_project_step() {
    // select-2 / screen-3: the app bar's Undo button called `app.undo()` while Ctrl+Z calls
    // `undo_or_stroke`, so with Select Points open the button undid a project step, closed the
    // tool and lost all marks.
    let (mut app, p) = app_with_scene("cut_join_table");
    open_select(&mut app, Vec3::new(0.0, -260.0, 120.0), Vec3::new(0.0, 0.0, 10.0));
    let ctx = egui::Context::default();
    scancraft_ui::fonts::install(&ctx);
    // A project step in the history: Apply deletes a marked selection (the tool stays open).
    let at = screen_of_pass(&app, &p, Vec3::new(36.5, 0.0, 2.5));
    {
        let s = app.select.as_mut().unwrap();
        s.brush_px = 12.0;
    }
    app.select_begin_drag(at, false);
    app.select_end_drag();
    app.apply_select();
    run_jobs(&mut app);
    let after_apply = app.passes[0].layer.len();
    let steps = app.history.done_count();
    assert!(steps > 0, "Apply made a project step");
    assert!(app.wait_for_select_cache(RECT, Duration::from_secs(60)), "the view rebuilds after Apply");
    // Two strokes while the tool is open: mark a spot on the part's top, then take the same
    // marks away (two add strokes over the same place would leave nothing for the second to do).
    let at2 = screen_of_pass(&app, &p, Vec3::new(0.0, 0.0, 30.0));
    app.select_begin_drag(at2, false);
    app.select_end_drag();
    app.select_begin_drag(at2, true);
    app.select_end_drag();
    assert_eq!(app.select.as_ref().unwrap().strokes.len(), 2, "two strokes to take back");
    // Click the app bar's Undo: it takes back the last stroke only.
    click_app_bar_undo(&mut app, &ctx);
    assert_eq!(app.tool, Some(Tool::SelectPoints), "the tool stays open");
    assert_eq!(app.select.as_ref().unwrap().strokes.len(), 1, "one stroke is left");
    assert_eq!(app.passes[0].layer.len(), after_apply, "the pass is untouched");
    assert_eq!(app.history.done_count(), steps, "no project step was undone");
}

#[test]
fn select_piece_undo_restores_only_what_the_stroke_really_changed() {
    // select-1: Piece recorded every point of the piece, including the already marked ones, so
    // taking the stroke back flipped them all to the opposite state — a taken-back Shift+click
    // marked the whole part for deletion.
    let (mut app, p) = app_with_scene("cut_join_table");
    open_select(&mut app, Vec3::new(0.0, -260.0, 120.0), Vec3::new(0.0, 0.0, 10.0));
    // Brush some marks on the part's top and keep a copy of the marks.
    let at = screen_of_pass(&app, &p, Vec3::new(0.0, 0.0, 30.0));
    {
        let s = app.select.as_mut().unwrap();
        s.brush_px = 12.0;
    }
    app.select_begin_drag(at, false);
    app.select_end_drag();
    let brushed = app.select.as_ref().unwrap().marked();
    assert!(brushed > 0, "the brush marked points");
    let copy = (*app.select.as_ref().unwrap().marks[0].marks).clone();
    let strokes = app.select.as_ref().unwrap().strokes.len();
    // Piece add over the same place: the whole part is the piece, the brushed marks are in it.
    {
        let s = app.select.as_mut().unwrap();
        s.mode = crate::app_select::MarkMode::Piece;
    }
    app.select_click(at, false);
    assert!(app.wait_for_select_stroke(RECT, Duration::from_secs(60)), "the piece job finishes");
    assert!(app.select.as_ref().unwrap().marked() > brushed, "the piece marked more than the brush did");
    let piece_strokes = app.select.as_ref().unwrap().strokes.len();
    assert_eq!(piece_strokes, strokes + 1, "the piece stroke is one undo step");
    // The same piece again, already fully marked: no change is left, so no stroke is recorded.
    app.select_click(at, false);
    assert!(app.wait_for_select_stroke(RECT, Duration::from_secs(60)), "the second piece job finishes");
    assert!(app.select.as_ref().unwrap().marked() > brushed, "the whole part is still marked");
    assert_eq!(app.select.as_ref().unwrap().strokes.len(), piece_strokes, "a stroke that changed nothing is not recorded");
    assert!(app.select_undo_stroke(), "undo takes the piece stroke back");
    assert_eq!((*app.select.as_ref().unwrap().marks[0].marks).clone(), copy, "Piece add: the marks are exactly what they were");
    // Piece erase on a partly marked piece: undo restores the brushed marks, not the whole part.
    app.select_click(at, true);
    assert!(app.wait_for_select_stroke(RECT, Duration::from_secs(60)), "the erase job finishes");
    assert!(app.select.as_ref().unwrap().marked() < brushed, "the piece took the brushed marks away");
    assert!(app.select_undo_stroke(), "undo takes the erase stroke back");
    assert_eq!((*app.select.as_ref().unwrap().marks[0].marks).clone(), copy, "Piece erase: the marks are exactly what they were");
}

#[test]
fn select_marks_version_does_not_restart_when_the_tool_reopens() {
    // select-3: `marks_version` restarted at 0 when the tool opened, so after a close and reopen
    // an old proposal counted as current — Apply would have deleted the old marks.
    let (mut app, p) = app_with_scene("cut_join_table");
    open_select(&mut app, Vec3::new(0.0, -260.0, 120.0), Vec3::new(0.0, 0.0, 10.0));
    let at = screen_of_pass(&app, &p, Vec3::new(0.0, 0.0, 30.0));
    app.select_begin_drag(at, false);
    app.select_end_drag();
    assert!(app.wait_for_proposal(Duration::from_secs(60)), "the preview of the first selection is counted");
    let spec_a = app.tool_spec(Tool::SelectPoints).expect("the open tool's spec");
    assert!(app.current_proposal(&spec_a).is_some(), "that proposal is current");
    // Hold the proposal job with a channel that never answers: whatever is counted next stays
    // pending, so only an old proposal could answer for the new marks.
    let (_hold, rx) = std::sync::mpsc::channel::<Result<crate::removal::Proposal, String>>();
    app.proposal_job = Some((0, rx));
    // Close and reopen the tool, then mark B with one stroke of the same size and place.
    app.open_tool(Tool::SelectPoints);
    assert!(app.wait_for_select_cache(RECT, Duration::from_secs(60)), "the view rebuilds");
    app.select_begin_drag(at, false);
    app.select_end_drag();
    let spec_b = app.tool_spec(Tool::SelectPoints).expect("the reopened tool's spec");
    assert!(app.current_proposal(&spec_b).is_none(), "the proposal of the old marks is not current for the new ones");
}

#[test]
fn select_points_outside_the_camera_planes_are_not_marked_and_do_not_hide() {
    // select-4: `View::project` accepted points nearer than the camera draws (inside its near
    // plane): they could be marked unseen, and they hid the visible surface behind them.
    // One plate 3 mm in front of the eye (the app camera's near plane is 5 mm) and one 40 mm
    // behind it.
    let (mut pts, mut nrm) = plate(-30.0, 30.0, -30.0, 30.0, -97.0, 0.5);
    let near_pts = pts.len();
    let (far_pts, far_nrm) = plate(-30.0, 30.0, -30.0, 30.0, -57.0, 0.5);
    pts.extend(far_pts);
    nrm.extend(far_nrm);
    let eye = Vec3::new(0.0, -100.0, 0.0);
    let mut v = view(eye, Vec3::ZERO, Vec3::Z, [0.0, 0.0, 800.0, 600.0], 45.0);
    v.near = 5.0;
    v.far = 5000.0;
    // The near plate projects to nothing (x = NaN); the far plate's middle is in view.
    for (i, q) in pts.iter().enumerate() {
        let x = v.project(*q).map_or(f32::NAN, |(x, _, _)| x);
        if i < near_pts {
            assert!(x.is_nan(), "a point inside the near plane is not markable (point {i})");
        }
    }
    let middle = pts.iter().position(|q| (*q - Vec3::new(0.0, -57.0, 0.0)).length() < 0.01).expect("the far plate's middle");
    assert!(v.project(pts[middle]).is_some(), "the far plate's middle projects");
    // And the near plate hides nothing: the far plate's middle counts as front.
    let inputs = [FrontInput { points: &pts, normals: &nrm }];
    let tv = &front_test(&inputs, &v, 1.0, LAYER_MM)[0];
    let near_visible = (0..near_pts).filter(|&i| tv.points[i].visible).count();
    assert_eq!(near_visible, 0, "no point inside the near plane counts as front");
    assert!(tv.points[middle].visible, "the far plate's middle is visible behind the near plate");
    // The app's view takes the planes from the camera.
    let (mut app, _) = app_with_scene("cut_join_table");
    open_select(&mut app, Vec3::new(0.0, -260.0, 120.0), Vec3::new(0.0, 0.0, 10.0));
    let sv = app.select_view(RECT);
    assert_eq!(sv.near, app.camera.z_near, "the view's near plane is the camera's");
    assert_eq!(sv.far, app.camera.z_far, "the view's far plane is the camera's");
}

#[test]
fn select_a_refused_apply_keeps_the_card_and_the_marks() {
    // Review finding 6: run_tool closed the card as soon as the apply job was spawned, so a
    // refusal ("Nothing would be left ...") left the user no way to adjust the marks it asked
    // for, and reopening started them empty.
    let (mut app, p) = app_with_scene("cut_join_table");
    open_select(&mut app, Vec3::new(0.0, -260.0, 120.0), Vec3::new(0.0, 0.0, 10.0));
    app.select_invert(); // mark every point: nothing would be left
    let marked = app.select.as_ref().unwrap().marked();
    assert!(marked > 0);
    app.run_tool(Tool::SelectPoints);
    run_jobs(&mut app);
    assert!(app.status.contains("Nothing would be left"), "refused with a plain reason: {}", app.status);
    assert_eq!(app.tool, Some(Tool::SelectPoints), "the card stays open after a refusal");
    assert_eq!(app.select.as_ref().unwrap().marked(), marked, "the marks are still there to adjust");
    // Adjust and apply again: this time it goes through, and the card stays open with an empty
    // selection (the owner's request: repair several spots in one visit).
    app.select_clear();
    {
        let s = app.select.as_mut().unwrap();
        s.brush_px = 12.0;
    }
    let at = screen_of_pass(&app, &p, Vec3::new(36.5, 0.0, 2.5));
    app.select_begin_drag(at, false);
    app.select_end_drag();
    let marked2 = app.select.as_ref().unwrap().marked();
    assert!(marked2 > 0 && marked2 < marked, "a few points marked instead ({marked2})");
    let before = app.passes[0].layer.len();
    app.run_tool(Tool::SelectPoints);
    run_jobs(&mut app);
    assert_eq!(app.passes[0].layer.len(), before - marked2, "the marked points went");
    assert_eq!(app.tool, Some(Tool::SelectPoints), "a successful apply keeps the card open");
    assert_eq!(app.select.as_ref().unwrap().marked(), 0, "with an empty selection");
    assert_eq!(app.select.as_ref().unwrap().goes, crate::removal::Goes::Marked, "What goes returns to The marked points");
    // The marks were rebuilt for the surface as it is now, and marking goes on.
    assert_eq!(app.select.as_ref().unwrap().marks[0].marks.len(), app.passes[0].layer.len(), "the marks fit the new surface");
    assert!(app.wait_for_select_cache(RECT, Duration::from_secs(60)), "the view cache rebuilds");
    let top = screen_of_pass(&app, &p, Vec3::new(0.0, 0.0, 30.0));
    app.select_begin_drag(top, false);
    app.select_end_drag();
    assert!(app.select.as_ref().unwrap().marked() > 0, "marking goes on after the apply");
}

#[test]
fn select_the_brush_size_is_kept_for_the_session() {
    // The owner's fault: the brush size was forgotten when the tool closed.
    let (mut app, p) = app_with_scene("cut_join_table");
    open_select(&mut app, Vec3::new(0.0, -260.0, 120.0), Vec3::new(0.0, 0.0, 10.0));
    app.set_select_brush_px(42.0);
    assert_eq!(app.select.as_ref().unwrap().brush_px, 42.0);
    app.close_tool();
    assert_eq!(app.tool, None);
    // Reopening the tool (also in another tab) starts with the session's size.
    open_select(&mut app, Vec3::new(0.0, -260.0, 120.0), Vec3::new(0.0, 0.0, 10.0));
    assert_eq!(app.select.as_ref().unwrap().brush_px, 42.0, "the size survives closing the tool");
    let _ = p;
}

#[test]
fn select_double_click_still_fits_the_view() {
    // Review finding 7: select_handles returned true on response.clicked(), which egui also sets
    // on the second click of a double-click, so camera_input never saw the double-click and the
    // view never fitted (and the second click dabbed again).
    let (mut app, _p) = app_with_scene("cut_join_table");
    open_select(&mut app, Vec3::new(0.0, -260.0, 120.0), Vec3::new(0.0, 0.0, 10.0));
    let ctx = egui::Context::default();
    scancraft_ui::fonts::install(&ctx);
    // Move the camera far away, so a fit visibly changes it.
    app.camera.eye = Vec3::new(0.0, -2000.0, 900.0);
    let before = app.camera.eye;
    let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1600.0, 1000.0));
    let at = egui::pos2(800.0, 500.0);
    let click = |pressed: bool| egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
    let frame = |app: &mut ScanCraftApp, events: Vec<egui::Event>, time: f64| {
        let input = egui::RawInput { screen_rect: Some(screen), events, time: Some(time), ..Default::default() };
        let _ = crate::test_frame::run_ui(&ctx, input, |ui| crate::ui_viewport::central(app, ui));
    };
    // Two clicks at the same spot 0.1 s apart (egui's double-click window is 0.3 s).
    frame(&mut app, vec![egui::Event::PointerMoved(at), click(true)], 1.00);
    frame(&mut app, vec![click(false)], 1.05);
    frame(&mut app, vec![click(true)], 1.10);
    frame(&mut app, vec![click(false)], 1.15);
    assert!(app.camera.eye != before, "the double-click fitted the view (eye {:?} -> {:?})", before, app.camera.eye);
}

// ---------------------------------------------------------------------------------------------
// Second review (docs/reports/2026-12-28-select-points.md, "Second review"): the front test's
// flat splat discs made a slanted surface hide itself unless a slope margin excused its own
// span — and that margin then excused real occluders too. Discs now carry their tangent plane
// and the margin is the flat base depth for every slant.

/// A flat sheet in the z = 0 plane, x, y in [-half, half] on `pitch`, every normal `n`.
fn flat_sheet(half: f32, pitch: f32, n: Vec3) -> (Vec<Vec3>, Vec<Vec3>) {
    let mut pts = Vec::new();
    let mut nrm = Vec::new();
    let k = (2.0 * half / pitch).round() as usize;
    for j in 0..=k {
        for i in 0..=k {
            pts.push(Vec3::new(-half + i as f32 * pitch, -half + j as f32 * pitch, 0.0));
            nrm.push(n);
        }
    }
    (pts, nrm)
}

#[test]
fn select_front_only_marks_a_one_sided_sheet_seen_from_behind_at_a_tilt() {
    // Finding A: a back-facing point got the base margin only, so on a tilted one-sided sheet
    // seen from behind its own neighbours' flat discs lay more than 0.3 mm closer and the sheet
    // hid itself (144 of 6561 marked at 45° below, 81 at 30°; 339 of 1681 at 60° below from
    // 300 mm at 1 mm pitch). The disc now splats the sheet's own plane, so the sheet marks from
    // either side at any slant below the graze guard.
    for (dist, pitch) in [(150.0f32, 0.5f32), (300.0, 1.0)] {
        let (pts, nrm) = flat_sheet(20.0, pitch, Vec3::Z);
        let inputs = [FrontInput { points: &pts, normals: &nrm }];
        for elev_deg in [60.0f32, 45.0, 30.0] {
            let e = elev_deg.to_radians();
            // Below the sheet (the back of a one-sided scan) and, as the control, above it.
            for above in [false, true] {
                let (eye, up) = if above {
                    (Vec3::new(0.0, -dist * e.cos(), dist * e.sin()), Vec3::new(0.0, e.sin(), e.cos()))
                } else {
                    (Vec3::new(0.0, -dist * e.cos(), -dist * e.sin()), Vec3::new(0.0, -e.sin(), e.cos()))
                };
                let v = view(eye, Vec3::ZERO, up, [0.0, 0.0, 800.0, 600.0], 45.0);
                let tv = &front_test(&inputs, &v, 1.0, LAYER_MM)[0];
                let visible = tv.points.iter().filter(|p| p.visible).count();
                let side = if above { "above" } else { "below" };
                eprintln!("{side} {dist} mm pitch {pitch} elev {elev_deg}: {visible} of {}", pts.len());
                assert!(
                    visible * 100 >= pts.len() * 99,
                    "the sheet is marked from {side} at {elev_deg}° elevation, {dist} mm, pitch {pitch} ({visible} of {})",
                    pts.len()
                );
            }
        }
    }
}

#[test]
fn select_front_only_marks_a_tilted_wall_whose_normals_are_flipped() {
    // Finding A, second half: the same self-hiding happened from the front when the normals
    // pointed the wrong way (imports guess signs on one-sided surfaces; old merged.ply files
    // carry placeholders). A flipped normal spans the same tangent plane, so the disc splats the
    // wall's own slope and the wall marks whichever way its normals point. (A placeholder like
    // [0, 0, 1] on a vertical wall still describes the wrong plane — a data problem, unchanged.)
    let (s, c) = (45.0f32.to_radians().sin(), 45.0f32.to_radians().cos());
    let mut pts = Vec::new();
    let mut nrm_true = Vec::new();
    let mut nrm_flipped = Vec::new();
    let pitch = 0.5;
    let k = (40.0 / pitch) as usize;
    for j in 0..=k {
        for i in 0..=k {
            let x = -20.0 + i as f32 * pitch;
            let u = -20.0 + j as f32 * pitch;
            pts.push(Vec3::new(x, u * c, u * s));
            nrm_true.push(Vec3::new(0.0, -s, c));
            nrm_flipped.push(Vec3::new(0.0, s, -c));
        }
    }
    let v = view(Vec3::new(0.0, -150.0, 0.0), Vec3::ZERO, Vec3::Z, [0.0, 0.0, 800.0, 600.0], 45.0);
    for (nrm, name) in [(&nrm_true, "true"), (&nrm_flipped, "flipped")] {
        let inputs = [FrontInput { points: &pts, normals: nrm }];
        let tv = &front_test(&inputs, &v, 1.0, LAYER_MM)[0];
        let visible = tv.points.iter().filter(|p| p.visible).count();
        eprintln!("{name} normals: {visible} of {}", pts.len());
        assert!(visible * 100 >= pts.len() * 99, "the wall is marked with {name} normals ({visible} of {})", pts.len());
    }
}

/// The finding-B scene: a face-on plate at y = 0 (normal -Y) and a front-facing sheet slanted
/// `slant_deg` from face-on behind it, its nearest row `gap` mm behind the plate. Returns the
/// points, normals and the index the sheet starts at.
fn plate_and_steep_sheet(slant_deg: f32, pitch: f32, gap: f32, with_plate: bool) -> (Vec<Vec3>, Vec<Vec3>, usize) {
    let s = slant_deg.to_radians();
    let (sn, cs) = (s.sin(), s.cos());
    let mut pts = Vec::new();
    let mut nrm = Vec::new();
    if with_plate {
        let k = (60.0 / pitch) as usize;
        for j in 0..=k {
            for i in 0..=k {
                pts.push(Vec3::new(-30.0 + i as f32 * pitch, 0.0, -30.0 + j as f32 * pitch));
                nrm.push(Vec3::new(0.0, -1.0, 0.0));
            }
        }
    }
    let plate_n = pts.len();
    // The sheet's normal (0, -cos, sin) faces the camera (-Y side) but is slanted `slant_deg`
    // from face-on; the sheet runs back along (0, sin, cos) from (0, gap, 0).
    let n = Vec3::new(0.0, -cs, sn);
    let kx = (40.0 / pitch) as usize;
    let ku = (20.0 / pitch) as usize;
    for j in 0..=ku {
        for i in 0..=kx {
            let x = -20.0 + i as f32 * pitch;
            let u = j as f32 * pitch;
            pts.push(Vec3::new(x, gap + u * sn, u * cs));
            nrm.push(n);
        }
    }
    (pts, nrm, plate_n)
}

#[test]
fn select_front_only_hides_a_steep_sheet_behind_a_plate() {
    // Finding B: a front-facing but steeply slanted surface behind an occluder was excused by
    // its own slope margin (base + the depth its surface spans across the disc), which grows
    // with pitch and view distance — marked points lay up to 10 mm behind the plate, invisibly
    // red, and Apply deleted them. The disc now splats the sheet's own plane, so the margin is
    // the flat base depth at every slant: only sheet points within FRONT_BASE_MM of the plate
    // stay marked.
    for (slant, pitch, dist) in [
        (70.0f32, 0.5f32, 200.0f32),
        (70.0, 0.5, 500.0),
        (70.0, 1.0, 800.0),
        (79.0, 0.5, 200.0),
        (79.0, 0.5, 500.0),
        (79.0, 1.0, 800.0),
    ] {
        let gap = 0.2;
        let (pts, nrm, plate_n) = plate_and_steep_sheet(slant, pitch, gap, true);
        let inputs = [FrontInput { points: &pts, normals: &nrm }];
        let v = view(Vec3::new(0.0, -dist, 0.0), Vec3::ZERO, Vec3::Z, [0.0, 0.0, 800.0, 600.0], 45.0);
        let tv = &front_test(&inputs, &v, 1.0, LAYER_MM)[0];
        let mut deepest = 0.0f32;
        let mut visible = 0usize;
        for i in plate_n..pts.len() {
            if tv.points[i].visible {
                visible += 1;
                deepest = deepest.max(pts[i].y);
            }
        }
        eprintln!("slant {slant} pitch {pitch} dist {dist}: {visible} sheet points marked, deepest {deepest:.2} mm behind the plate");
        assert!(
            deepest <= gap + FRONT_BASE_MM + 0.05,
            "no sheet point beyond the base margin stays marked at slant {slant}, pitch {pitch}, {dist} mm (deepest {deepest:.2} mm)"
        );
        // Control: without the plate the same sheet is fully marked (nothing lies in front of
        // it) — the old flat discs self-hid 14-24 % of it at these slants.
        let (pts2, nrm2, _) = plate_and_steep_sheet(slant, pitch, gap, false);
        let inputs2 = [FrontInput { points: &pts2, normals: &nrm2 }];
        let tv2 = &front_test(&inputs2, &v, 1.0, LAYER_MM)[0];
        let visible2 = tv2.points.iter().filter(|p| p.visible).count();
        assert!(
            visible2 * 100 >= pts2.len() * 99,
            "the sheet alone is fully marked at slant {slant}, pitch {pitch}, {dist} mm ({visible2} of {})",
            pts2.len()
        );
    }
}

// ------------------------------------------------- The repair actions (Flatten / Smooth / Fill Gap)

use crate::removal::SelectAction;
use scancraft_align::repair::FlatSurface;

/// An app whose single pass is exactly `points` (imported, identity placement: pass frame =
/// project frame), on the Clean stage.
fn app_with_cloud(name: &str, points: Vec<Point3D>) -> ScanCraftApp {
    let rt = Arc::new(tokio::runtime::Runtime::new().unwrap());
    let mut app = ScanCraftApp::new(rt, StartConnection::None, None);
    let mut meta = PassMeta::imported(format!("{name}.ply"));
    meta.alignment = AlignState::Reference;
    let cloud = scancraft_core::PointCloud::from_points(points);
    app.passes.push(ScanPass {
        id: 1,
        name: name.into(),
        layer: CloudLayer::new(cloud.clone(), 1 << 40),
        frames: 0,
        tracker: Arc::new(std::sync::Mutex::new(scancraft_slam::Tracker::new())),
        keyframes: Vec::new(),
        meta,
        tinted: None,
        mask: isolation::cache_for(None, false),
        surface: Some(Arc::new(cloud.clone())),
        edit: Some(Arc::new(cloud)),
        rgb_keyframes: Vec::new(),
        markers: Vec::new(),
    });
    app.stage = Stage::Clean;
    app
}

/// A noisy plane patch z = 0: `half` mm half width on a `pitch` mm grid, normals up.
fn noisy_plane(half: f32, pitch: f32, noise_amplitude: f32, seed: u32) -> Vec<Point3D> {
    let mut rnd = noise(seed);
    let n = (2.0 * half / pitch).floor() as i32;
    let mut pts = Vec::new();
    for iy in -n..=n {
        for ix in -n..=n {
            let (x, y) = (ix as f32 * pitch, iy as f32 * pitch);
            pts.push(Point3D::new([x, y, noise_amplitude * rnd()]).with_normal([0.0, 0.0, 1.0]));
        }
    }
    pts
}

/// Sets the open Select Points tool's marks directly (marking itself is tested elsewhere): one
/// bit per point of the pass's own surface, in its order.
fn set_marks(app: &mut ScanCraftApp, f: impl Fn(Vec3) -> bool) {
    let cloud = app.passes[0].source().editable().expect("the surface");
    let s = app.select.as_mut().expect("the tool is open");
    for m in s.marks.iter_mut() {
        let bits: Vec<u8> = cloud.points.iter().map(|p| if f(Vec3::from(p.position)) { 1 } else { 0 }).collect();
        m.marks = Arc::new(bits);
    }
    s.marks_version += 1;
}

/// The pass's current surface as the Clean tools read it.
fn edit_cloud(app: &ScanCraftApp) -> scancraft_core::PointCloud {
    app.passes[0].source().editable().expect("the surface")
}

/// The RMS of the z heights of the points inside `|x|, |y| < limit`.
fn z_rms(c: &scancraft_core::PointCloud, limit: f32) -> f32 {
    let zs: Vec<f32> = c.points.iter().filter(|p| p.position[0].abs() < limit && p.position[1].abs() < limit).map(|p| p.position[2]).collect();
    (zs.iter().map(|z| z * z).sum::<f32>() / zs.len().max(1) as f32).sqrt()
}

#[test]
fn select_flatten_moves_only_the_marked_and_apply_is_one_undo_step() {
    let pts = noisy_plane(20.0, 0.5, 0.1, 5);
    let n = pts.len();
    let mut app = app_with_cloud("flat", pts);
    open_select(&mut app, Vec3::new(0.0, 0.0, 120.0), Vec3::Z);
    {
        let s = app.select.as_mut().unwrap();
        s.action = SelectAction::Flatten;
        s.surface = FlatSurface::Plane;
    }
    // Mark the central square; the rim stays unmarked.
    set_marks(&mut app, |p| p.x.abs() < 10.0 && p.y.abs() < 10.0);
    assert!(app.wait_for_proposal(Duration::from_secs(60)), "the preview is computed");
    let summary = app.proposal_summary(Tool::SelectPoints).expect("a summary");
    assert!(summary.contains("Moves"), "{summary}");
    let before = edit_cloud(&app);
    app.apply_select();
    run_jobs(&mut app);
    let after = edit_cloud(&app);
    assert_eq!(after.len(), n, "flatten moves points, it adds none");
    // Unmarked points are bit for bit the same.
    for (i, p) in before.points.iter().enumerate() {
        let q = Vec3::from(p.position);
        if q.x.abs() >= 10.0 || q.y.abs() >= 10.0 {
            assert_eq!(p, &after.points[i], "unmarked point {i} changed");
        }
    }
    // The marked points lie on one plane now: their z spread is far smaller.
    assert!(z_rms(&after, 10.0) < 0.2 * z_rms(&before, 10.0), "spread {} -> {}", z_rms(&before, 10.0), z_rms(&after, 10.0));
    // The tool stays open with an empty selection.
    assert_eq!(app.tool, Some(Tool::SelectPoints));
    assert_eq!(app.select.as_ref().unwrap().marked(), 0);
    // One undo step takes the whole repair back, bit for bit.
    app.undo();
    run_jobs(&mut app);
    let undone = edit_cloud(&app);
    for (a, b) in before.points.iter().zip(undone.points.iter()) {
        assert_eq!(a, b, "undo restores the surface bit for bit");
    }
}

#[test]
fn select_smooth_takes_the_noise_out_and_keeps_the_unmarked() {
    let pts = noisy_plane(20.0, 0.5, 0.15, 7);
    let mut app = app_with_cloud("noisy", pts);
    open_select(&mut app, Vec3::new(0.0, 0.0, 120.0), Vec3::Z);
    {
        let s = app.select.as_mut().unwrap();
        s.action = SelectAction::Smooth;
        s.strength = 3;
    }
    set_marks(&mut app, |p| p.x.abs() < 10.0 && p.y.abs() < 10.0);
    assert!(app.wait_for_proposal(Duration::from_secs(60)), "the preview is computed");
    let before = edit_cloud(&app);
    app.apply_select();
    run_jobs(&mut app);
    let after = edit_cloud(&app);
    for (i, p) in before.points.iter().enumerate() {
        let q = Vec3::from(p.position);
        if q.x.abs() >= 10.0 || q.y.abs() >= 10.0 {
            assert_eq!(p, &after.points[i], "unmarked point {i} changed");
        }
    }
    assert!(z_rms(&after, 8.0) < 0.5 * z_rms(&before, 8.0), "RMS {} -> {}", z_rms(&before, 8.0), z_rms(&after, 8.0));
}

/// A plane with a 6 mm hole at the centre and the marks ringing it; returns (app, points before).
fn gap_app(seed: u32) -> (ScanCraftApp, usize) {
    let mut pts = noisy_plane(20.0, 0.4, 0.03, seed);
    pts.retain(|p| (p.position[0].powi(2) + p.position[1].powi(2)).sqrt() > 3.0);
    let n_before = pts.len();
    let mut app = app_with_cloud("gap", pts);
    open_select(&mut app, Vec3::new(0.0, 0.0, 120.0), Vec3::Z);
    {
        let s = app.select.as_mut().unwrap();
        s.action = SelectAction::Fill;
        s.widest_mm = 20.0;
    }
    set_marks(&mut app, |p| {
        let d = (p.x * p.x + p.y * p.y).sqrt();
        d > 3.0 && d < 7.0
    });
    (app, n_before)
}

#[test]
fn select_fill_adds_points_inside_the_marks_remembered_as_filled() {
    let (mut app, n_before) = gap_app(11);
    assert!(app.wait_for_proposal(Duration::from_secs(60)), "the preview is computed");
    let summary = app.proposal_summary(Tool::SelectPoints).expect("a summary");
    assert!(summary.contains("Fills with"), "{summary}");
    let before = edit_cloud(&app);
    app.apply_select();
    run_jobs(&mut app);
    let after = edit_cloud(&app);
    assert!(after.len() > n_before, "points were added");
    // The original points are bit for bit the same, in their order.
    for (i, p) in before.points.iter().enumerate() {
        assert_eq!(p, &after.points[i], "original point {i} changed");
    }
    // The new points carry the filled flag and sit inside the marks.
    let filled = &after.points[n_before..];
    assert!(filled.iter().all(|p| p.confidence == 0.0), "a filled point without the flag");
    assert!(
        filled.iter().all(|p| (p.position[0].powi(2) + p.position[1].powi(2)).sqrt() < 7.0),
        "a filled point outside the marks"
    );
    // They do not count for alignment: pass_input drops them (whole scene, no mask).
    let source = app.passes[0].source();
    let input = crate::app::project_ops::pass_input(&source, &app.passes[0].mask, true).expect("pass input");
    assert_eq!(input.points.len(), n_before, "pass_input drops the filled points");
    // One undo step takes the fill back.
    app.undo();
    run_jobs(&mut app);
    assert_eq!(edit_cloud(&app).len(), n_before, "undo removes the filled points");
}

/// The point layers the 3D view would draw now, without a window: the seam `central` builds its
/// frame from (`ui_viewport::scene_frame`), run inside one egui frame.
fn view_point_layers(app: &mut ScanCraftApp) -> Vec<Arc<Vec<scancraft_render::GpuPoint>>> {
    let ctx = egui::Context::default();
    scancraft_ui::fonts::install(&ctx);
    let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1200.0, 800.0));
    let mut layers = Vec::new();
    let _ = crate::test_frame::run_ui(&ctx, egui::RawInput { screen_rect: Some(screen), ..Default::default() }, |ui| {
        let view = ui.max_rect();
        let scene = crate::ui_viewport::scene_frame(app, &ui.ctx().clone(), view, 1.0);
        layers = scene.frame.points.into_iter().filter(|l| !l.overlay).map(|l| l.points).collect();
    });
    layers
}

/// After Apply the marks are cleared, so no preview shows the filled points any more: the open
/// tool keeps painting them teal itself (review finding 6), the view takes the vertex shading
/// for it, and closing the tool returns the pass to its own layer.
#[test]
fn select_fill_keeps_the_filled_points_teal_after_apply() {
    let (mut app, n_before) = gap_app(11);
    assert!(app.wait_for_proposal(Duration::from_secs(60)), "the preview is computed");
    app.apply_select();
    run_jobs(&mut app);
    let after = edit_cloud(&app);
    let filled = after.len() - n_before;
    assert!(filled > 0, "points were added");
    let s = app.select.as_ref().expect("the tool stays open after Apply");
    assert_eq!(s.marked(), 0, "the marks are cleared");
    // Let the post-Apply proposal settle (no marks: every target is skipped), so no stale
    // preview paints colours and the shading below comes from the tool's own teal layer.
    assert!(app.wait_for_proposal(Duration::from_secs(60)), "the empty proposal settles");
    assert!(
        app.shown_proposal().is_none_or(|p| p.parts.is_empty()),
        "no preview part covers the pass after Apply"
    );
    // The view draws the pass's filled points teal although no preview covers them now.
    let layers = view_point_layers(&mut app);
    let drawn = layers.iter().find(|l| l.len() == after.len()).expect("the pass is drawn");
    let mut teal = 0;
    for (i, p) in after.points.iter().enumerate() {
        let g = &drawn[i];
        if p.confidence == 0.0 {
            assert_eq!(g.color, crate::removal::FILLED_COLOUR, "filled point {i} is not teal after Apply");
            teal += 1;
        } else {
            assert_eq!(g.color, scancraft_render::GpuPoint::from_point(p).color, "original point {i} changed colour");
        }
    }
    assert_eq!(teal, filled, "every filled point is drawn teal");
    // The pass's colours arrive later, without a new generation: they are drawn too.
    let layer = &mut app.passes[0].layer;
    let first = after.points.iter().position(|p| p.confidence > 0.0).unwrap();
    Arc::make_mut(&mut layer.gpu)[first].color = [1, 2, 3, 255];
    layer.colour_upload = true;
    let layers = view_point_layers(&mut app);
    let drawn = layers.iter().find(|l| l.len() == after.len()).expect("the pass is drawn");
    assert_eq!(drawn[first].color, [1, 2, 3, 255], "the late colours are drawn");
    assert!(after.points.iter().zip(drawn.iter()).all(|(p, g)| p.confidence > 0.0 || g.color == crate::removal::FILLED_COLOUR));
    assert_eq!(
        app.display_shading(),
        scancraft_render::PointShading::Vertex,
        "the teal needs the vertex shading"
    );
    // Closing the tool lets the pass be drawn as it is again, in the user's shading.
    app.close_tool();
    let layers = view_point_layers(&mut app);
    let drawn = layers.iter().find(|l| l.len() == after.len()).expect("the pass is drawn");
    assert!(Arc::ptr_eq(drawn, &app.passes[0].layer.gpu), "without the tool the pass's own layer is drawn");
    assert_eq!(app.display_shading(), scancraft_render::PointShading::Lit, "the user's shading returns");
}

#[test]
fn select_fill_survives_save_and_open() {
    let (mut app, n_before) = gap_app(13);
    assert!(app.wait_for_proposal(Duration::from_secs(60)), "the preview is computed");
    app.apply_select();
    run_jobs(&mut app);
    let filled = edit_cloud(&app).len() - n_before;
    assert!(filled > 0, "points were added");
    // Save to a project folder and open it in a fresh app: the filled flag survives.
    let dir = crate::app::tests::temp_dir("select-fill-save");
    let folder = dir.join("gap_project");
    app.save_project(folder.clone());
    run_jobs(&mut app);
    assert_eq!(app.project.path.as_deref(), Some(folder.as_path()), "{}", app.status);
    // The first app lets go of the project's lock, so the fresh one can open the folder.
    crate::app::tests::release(&mut app);
    let rt = Arc::new(tokio::runtime::Runtime::new().unwrap());
    let mut reopened = ScanCraftApp::new(rt, StartConnection::None, None);
    reopened.open_project(folder.clone());
    run_jobs(&mut reopened);
    let cloud = reopened.passes[0].source().editable().expect("the surface");
    assert_eq!(cloud.len(), n_before + filled, "the reopened pass has the filled points");
    assert_eq!(cloud.points.iter().filter(|p| p.confidence == 0.0).count(), filled, "the filled flag survives save and open");
    // And they still do not count for alignment.
    let source = reopened.passes[0].source();
    let input = crate::app::project_ops::pass_input(&source, &reopened.passes[0].mask, true).expect("pass input");
    assert_eq!(input.points.len(), n_before, "pass_input drops the filled points after a reopen");
}

#[test]
fn select_flatten_refuses_a_bent_patch_with_a_sentence_with_numbers() {
    // A dome: no plane holds over the whole patch.
    let mut pts = noisy_plane(20.0, 0.5, 0.03, 17);
    for p in pts.iter_mut() {
        let (x, y) = (p.position[0], p.position[1]);
        p.position[2] += 0.02 * (x * x + y * y);
    }
    let mut app = app_with_cloud("dome", pts);
    open_select(&mut app, Vec3::new(0.0, 0.0, 120.0), Vec3::Z);
    {
        let s = app.select.as_mut().unwrap();
        s.action = SelectAction::Flatten;
        s.surface = FlatSurface::Plane;
    }
    set_marks(&mut app, |_| true);
    assert!(app.wait_for_proposal(Duration::from_secs(60)), "the preview is computed");
    // The refusal is the card's message, with numbers in it, and Apply is blocked.
    let summary = app.proposal_summary(Tool::SelectPoints).expect("a summary");
    assert!(summary.contains("not flat"), "{summary}");
    assert!(summary.chars().any(|c| c.is_ascii_digit()), "no numbers in: {summary}");
    assert!(app.proposal_apply_blocked(Tool::SelectPoints).is_some(), "Apply is blocked");
    let before = edit_cloud(&app);
    app.apply_select();
    run_jobs(&mut app);
    let after = edit_cloud(&app);
    assert_eq!(after.len(), before.len(), "nothing applied");
    for (a, b) in before.points.iter().zip(after.points.iter()) {
        assert_eq!(a, b, "a refused repair changes nothing");
    }
}

/// A refused repair keeps the marks in view: "mark a smaller area" needs something to point at.
/// (Before, the plain surface came back with "1,702 points" marked and none to be seen.)
#[test]
fn select_a_refused_repair_still_shows_the_marks() {
    let mut pts = noisy_plane(20.0, 0.5, 0.03, 17);
    for p in pts.iter_mut() {
        p.position[2] += 0.02 * (p.position[0] * p.position[0] + p.position[1] * p.position[1]);
    }
    let mut app = app_with_cloud("dome", pts);
    open_select(&mut app, Vec3::new(0.0, 0.0, 120.0), Vec3::Z);
    {
        let s = app.select.as_mut().unwrap();
        s.action = SelectAction::Flatten;
        s.surface = FlatSurface::Plane;
    }
    set_marks(&mut app, |p| p.x > 0.0);
    assert!(app.wait_for_proposal(Duration::from_secs(60)), "the preview is computed");
    assert!(app.proposal_summary(Tool::SelectPoints).is_some_and(|s| s.contains("not flat")));
    assert!(app.proposal_apply_blocked(Tool::SelectPoints).is_some(), "Apply stays blocked");
    let cloud = edit_cloud(&app);
    assert_eq!(app.display_shading(), scancraft_render::PointShading::Vertex, "or the tint is not drawn");
    let layers = view_point_layers(&mut app);
    let drawn = layers.iter().find(|l| l.len() == cloud.len()).expect("the pass is drawn");
    for (p, g) in cloud.points.iter().zip(drawn.iter()) {
        let plain = scancraft_render::GpuPoint::from_point(p);
        assert_eq!(g.color != plain.color, p.position[0] > 0.0, "only the marked points are tinted: {:?}", p.position);
    }
    // The next wish replaces the picture: Delete counts the same marks.
    app.select.as_mut().unwrap().action = SelectAction::Delete;
    assert!(app.wait_for_proposal(Duration::from_secs(60)), "the next preview is computed");
    assert!(app.proposal_summary(Tool::SelectPoints).is_some_and(|s| s.starts_with("Deletes")));
    assert!(app.proposal_apply_blocked(Tool::SelectPoints).is_none());
}

/// The repair preview paints the marks: every marked point takes the move colour (a floor, so
/// the marked area shows even where the move is tiny), movers shade brighter by distance, the
/// unmarked points keep their colour bit for bit, and filled points show teal.
#[test]
fn select_repair_preview_paints_the_marks_and_keeps_the_rest() {
    let pts = noisy_plane(20.0, 0.5, 0.1, 5);
    let mut app = app_with_cloud("flat", pts);
    open_select(&mut app, Vec3::new(0.0, 0.0, 120.0), Vec3::Z);
    {
        let s = app.select.as_mut().unwrap();
        s.action = SelectAction::Flatten;
        s.surface = FlatSurface::Plane;
    }
    set_marks(&mut app, |p| p.x.abs() < 10.0 && p.y.abs() < 10.0);
    assert!(app.wait_for_proposal(Duration::from_secs(60)), "the preview is computed");
    let proposal = app.proposal.as_ref().expect("a proposal");
    let part = &proposal.parts[0];
    let own = edit_cloud(&app);
    assert_eq!(part.layer.len(), own.len(), "flatten adds no points");
    let distance = |a: [u8; 4], b: [u8; 4]| -> i32 { (0..3).map(|c| (a[c] as i32 - b[c] as i32).abs()).sum() };
    let m = crate::removal::MOVED_COLOUR;
    let moved4 = [m[0], m[1], m[2], 255];
    let (mut marked, mut unmarked) = (0, 0);
    for (i, p) in own.points.iter().enumerate() {
        let g = &part.layer[i];
        let own_c = scancraft_render::GpuPoint::from_point(p).color;
        if p.position[0].abs() < 10.0 && p.position[1].abs() < 10.0 {
            assert!(
                distance(g.color, moved4) < distance(own_c, moved4),
                "marked point {i} is not tinted: {:?} from {:?}",
                g.color,
                own_c
            );
            marked += 1;
        } else {
            assert_eq!(g.color, own_c, "unmarked point {i} changed colour");
            unmarked += 1;
        }
    }
    assert!(marked > 100 && unmarked > 100, "marked {marked}, unmarked {unmarked}");
    // Fill: the new points show teal in the preview, appended after the original ones.
    let (mut app, n_before) = gap_app(11);
    assert!(app.wait_for_proposal(Duration::from_secs(60)), "the preview is computed");
    let proposal = app.proposal.as_ref().expect("a proposal");
    let part = &proposal.parts[0];
    assert!(part.layer.len() > n_before, "the preview holds the filled points");
    for g in &part.layer[n_before..] {
        assert_eq!(g.color, crate::removal::FILLED_COLOUR, "a filled point is not teal");
    }
}

/// A Delete preview on a pass with filled points shows them teal: the preview paints into the
/// colour bytes, so the view switches to the vertex shading for it (the lit shading would hide
/// the teal). A Delete preview without filled points keeps the user's shading (pinned by
/// `select_repair_leaves_a_shown_pass_with_too_few_marks_as_it_is`).
#[test]
fn select_repair_delete_preview_shows_filled_points_teal() {
    let mut pts = noisy_plane(20.0, 0.5, 0.1, 5);
    // A stretch of the plane reads as filled (confidence 0), like Fill Gap leaves it.
    for p in pts.iter_mut() {
        if p.position[0] > 5.0 && p.position[0] < 15.0 && p.position[1].abs() < 10.0 {
            p.confidence = 0.0;
        }
    }
    let mut app = app_with_cloud("flat", pts);
    open_select(&mut app, Vec3::new(0.0, 0.0, 120.0), Vec3::Z);
    // Delete, marking a corner away from the filled stretch (a marked filled point stays red).
    app.select.as_mut().unwrap().action = SelectAction::Delete;
    set_marks(&mut app, |p| p.x > -5.0 && p.x < 0.0 && p.y.abs() < 5.0);
    assert!(app.wait_for_proposal(Duration::from_secs(60)), "the preview is computed");
    let proposal = app.proposal.as_ref().expect("a proposal");
    let part = &proposal.parts[0];
    assert!(part.shows_colours, "the filled points paint the preview");
    assert_eq!(
        app.display_shading(),
        scancraft_render::PointShading::Vertex,
        "the teal needs the vertex shading"
    );
    let own = edit_cloud(&app);
    let mut teal = 0;
    for (p, g) in own.points.iter().zip(part.layer.iter()) {
        if p.confidence == 0.0 {
            assert_eq!(g.color, crate::removal::FILLED_COLOUR, "a filled point is not teal");
            teal += 1;
        }
    }
    assert!(teal > 50, "filled points seen: {teal}");
}

/// A shown pass with too few marks for the action is left as it is, not a refusal of the
/// whole preview: front-only marking hits one pass, and a pass behind keeps a few strays.
#[test]
fn select_repair_leaves_a_shown_pass_with_too_few_marks_as_it_is() {
    let pts = noisy_plane(20.0, 0.5, 0.1, 5);
    let mut app = app_with_cloud("flat", pts.clone());
    let mut behind = pts.clone();
    for p in behind.iter_mut() {
        p.position[2] -= 2.0;
    }
    let cloud2 = scancraft_core::PointCloud::from_points(behind);
    let mut meta2 = PassMeta::imported("flat2.ply".to_string());
    meta2.alignment = AlignState::Reference;
    app.passes.push(ScanPass {
        id: 2,
        name: "flat2".into(),
        layer: CloudLayer::new(cloud2.clone(), 1 << 40),
        frames: 0,
        tracker: Arc::new(std::sync::Mutex::new(scancraft_slam::Tracker::new())),
        keyframes: Vec::new(),
        meta: meta2,
        tinted: None,
        mask: isolation::cache_for(None, false),
        surface: Some(Arc::new(cloud2.clone())),
        edit: Some(Arc::new(cloud2)),
        rgb_keyframes: Vec::new(),
        markers: Vec::new(),
    });
    open_select(&mut app, Vec3::new(0.0, 0.0, 120.0), Vec3::Z);
    let clouds: Vec<Vec<Vec3>> = app
        .passes
        .iter()
        .map(|p| p.source().editable().expect("the surface").points.iter().map(|q| Vec3::from(q.position)).collect())
        .collect();
    {
        let s = app.select.as_mut().unwrap();
        s.action = SelectAction::Flatten;
        s.surface = FlatSurface::Plane;
        assert_eq!(s.marks.len(), 2, "one marks entry per shown pass");
        for (k, m) in s.marks.iter_mut().enumerate() {
            let bits: Vec<u8> = clouds[k]
                .iter()
                .enumerate()
                .map(|(i, q)| {
                    if k == 0 {
                        // The central square on the first pass.
                        if q.x.abs() < 10.0 && q.y.abs() < 10.0 { 1 } else { 0 }
                    } else if i < 2 {
                        // Two stray marks on the pass behind.
                        1
                    } else {
                        0
                    }
                })
                .collect();
            m.marks = Arc::new(bits);
        }
        s.marks_version += 1;
    }
    assert!(app.wait_for_proposal(Duration::from_secs(60)), "the preview is computed");
    let proposal = app.proposal.as_ref().expect("a proposal");
    assert_eq!(proposal.parts.len(), 1, "only the marked pass is repaired");
    assert_eq!(proposal.skipped.len(), 1, "the pass with two strays is left as it is");
    assert!(proposal.skipped[0].contains("too few marks to flatten"), "{}", proposal.skipped[0]);
    let summary = app.proposal_summary(Tool::SelectPoints).expect("a summary");
    assert!(summary.contains("Moves"), "{summary}");
    // The viewport draws this layer: proposal_layer answers for the pass's current generation.
    let drawn = app.proposal_layer(crate::model::CleanTarget::Pass(1), app.passes[0].layer.generation);
    assert!(drawn.is_some(), "the viewport would draw the repair preview layer");
    // ... and shows its colours: a repair preview forces the vertex shading (the lit shading
    // ignores vertex colours), while a Delete preview keeps the user's shading (its red comes
    // through the shader's mark pass in every mode).
    assert_eq!(app.display_shading(), scancraft_render::PointShading::Vertex, "the repair preview shows its colours");
    {
        let s = app.select.as_mut().unwrap();
        s.action = SelectAction::Delete;
    }
    assert!(app.wait_for_proposal(Duration::from_secs(60)), "the delete preview is computed");
    assert_eq!(app.display_shading(), scancraft_render::PointShading::Lit, "a delete preview keeps the shading");
}

/// A noisy plane patch like `noisy_plane`, but with normals that vary a little (a captured
/// pass has real normals; all-[0,0,1] reads as the placeholder pattern and is estimated).
fn noisy_plane_real_normals(half: f32, pitch: f32, noise_amplitude: f32, seed: u32, hole_strip: bool) -> Vec<Point3D> {
    let mut rnd = noise(seed);
    let n = (2.0 * half / pitch).floor() as i32;
    let mut pts = Vec::new();
    for iy in -n..=n {
        for ix in -n..=n {
            let (x, y) = (ix as f32 * pitch, iy as f32 * pitch);
            if hole_strip && x.abs() <= 5.0 * pitch {
                continue; // a real gap: no points in the strip (Fill needs empty cells)
            }
            let (nx, ny) = (0.05 * rnd(), 0.05 * rnd());
            let ln = (nx * nx + ny * ny + 1.0).sqrt();
            pts.push(Point3D::new([x, y, noise_amplitude * rnd()]).with_normal([nx / ln, ny / ln, 1.0 / ln]));
        }
    }
    pts
}

/// The brief's speed check: 200 000 marked points preview in under a second (release), and
/// 5 million points stay usable. Prints the app preview beside the library maths alone, so an
/// over-budget number says which side it is on. Run with `--ignored --nocapture`.
#[test]
#[ignore]
fn select_repair_speed() {
    for (half, label) in [(250.0f32, "1 M points"), (558.0, "5 M points")] {
        let pts = noisy_plane_real_normals(half, 1.0, 0.05, 3, true);
        let n = pts.len();
        let mut app = app_with_cloud("speed", pts);
        open_select(&mut app, Vec3::new(0.0, 0.0, 4000.0), Vec3::Z);
        // 200 000 marked: a 455 x 455 mm square at 1 mm pitch round a 10 mm strip hole through
        // the middle (Fill has a real gap to fill; the others see two rectangles).
        let mark = |p: Vec3| p.x.abs() < 227.0 && p.y.abs() < 227.0 && p.x.abs() > 5.0;
        for (action, name) in [
            (SelectAction::Delete, "delete"),
            (SelectAction::Flatten, "flatten"),
            (SelectAction::Smooth, "smooth"),
            (SelectAction::Fill, "fill"),
        ] {
            app.select.as_mut().unwrap().action = action;
            set_marks(&mut app, mark);
            let marked = app.select.as_ref().unwrap().marked();
            assert!(marked >= 200_000, "{marked} marked");
            let t0 = Instant::now();
            assert!(app.wait_for_proposal(Duration::from_secs(300)), "the preview is computed");
            let dt = t0.elapsed();
            let summary = app.proposal_summary(Tool::SelectPoints).unwrap_or_default();
            eprintln!("app   {name} on {label} ({n} points, {marked} marked): preview {dt:?} · {summary}");
            if action != SelectAction::Delete {
                // The brief's target: the repair preview under one second for 200 k marked.
                assert!(dt.as_secs_f32() < 1.0, "{name} on {label}: preview took {dt:?} for {marked} marked of {n}");
            }
        }
        // The library maths alone on the same cloud and marks (real normals, as read).
        let cloud = edit_cloud(&app);
        let bits: Vec<u8> = cloud.points.iter().map(|p| if mark(Vec3::from(p.position)) { 1 } else { 0 }).collect();
        let normals: Vec<Vec3> = cloud.points.iter().map(|p| Vec3::from(p.normal)).collect();
        let input = scancraft_align::repair::RepairInput { cloud: &cloud, marks: &bits, normals: &normals, real_normals: true };
        let t0 = Instant::now();
        let out = scancraft_align::repair::flatten(&input, FlatSurface::Auto).map(|r| r.moved.len());
        eprintln!("lib   flatten on {label}: {:?} · {}", t0.elapsed(), out.map(|v| v.to_string()).unwrap_or_else(|e| e));
        let t0 = Instant::now();
        let out = scancraft_align::repair::smooth(&input, 3).map(|r| r.moved.len());
        eprintln!("lib   smooth on {label}: {:?} · {}", t0.elapsed(), out.map(|v| v.to_string()).unwrap_or_else(|e| e));
        let t0 = Instant::now();
        let out = scancraft_align::repair::fill(&input, 20.0).map(|r| r.added);
        eprintln!("lib   fill on {label}: {:?} · {}", t0.elapsed(), out.map(|v| v.to_string()).unwrap_or_else(|e| e));
        // What estimating normals costs: the same cloud with the placeholder pattern.
        if n < 2_000_000 {
            let ph: Vec<Point3D> = cloud.points.iter().map(|p| Point3D::new(p.position).with_normal([0.0, 0.0, 1.0]).with_color(p.color)).collect();
            let mut app2 = app_with_cloud("speed-ph", ph);
            open_select(&mut app2, Vec3::new(0.0, 0.0, 4000.0), Vec3::Z);
            app2.select.as_mut().unwrap().action = SelectAction::Smooth;
            set_marks(&mut app2, mark);
            let t0 = Instant::now();
            assert!(app2.wait_for_proposal(Duration::from_secs(300)), "the preview is computed");
            eprintln!("app   smooth on {label} with placeholder normals (estimated): {:?}", t0.elapsed());
        }
    }
}
