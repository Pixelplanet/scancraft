//! Tests for the Select Points geometry (`crate::select`) on the synthetic scenes
//! (`crates/scancraft-synth`), which knows the label of every point (0 part, 1 sticker,
//! 2 table or clutter, 3 stray).

use glam::{Mat4, Vec3};
use scancraft_synth::app_pipeline::{self, PassData};
use scancraft_synth::scenes::{self, Options};

use crate::select::*;

/// A camera like the app's (`scancraft_render::Camera` with the default free view): perspective
/// over `rect` (left, top, width, height in points), looking from `eye` at `target`.
fn view(eye: Vec3, target: Vec3, up: Vec3, rect: [f32; 4], fov_y_deg: f32) -> View {
    let proj = Mat4::perspective_rh(fov_y_deg.to_radians(), rect[2] / rect[3], 1.0, 10000.0);
    View {
        vp: proj * Mat4::look_at_rh(eye, target, up),
        rect,
        scale: 2.0 * (fov_y_deg.to_radians() * 0.5).tan() / rect[3],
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
    let tvs = front_test(&inputs, &v, 1.0);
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
    // The same scene from above: the plate's top face (label 0) is the continuous front surface
    // and the strays (label 3) lie 0.35-1.14 mm behind it. The front test grows each front
    // point's disc over its sampling gaps (0.75 x the local spacing in world mm, whatever the
    // zoom), so no stray behind shows through — also zoomed far in.
    let p = pass("flat_laser_strays");
    let labels = p.labels.as_ref().expect("labels");
    let pts = positions(&p);
    let nrm = normals(&p);
    // Aim at the top-face point with the DEEPEST stray behind it (within 0.25 mm in x, y). The
    // stray must lie clearly beyond the "clearly in front" margin (FRONT_BASE_MM 0.3 mm plus the
    // disc's tilt term, up to ~0.3 mm more on noisy normals): strays inside that margin are not
    // hidden by design, so the test aims past it.
    let grid = NeighbourGrid::new(&pts, 0.6);
    let mut best: Option<(f32, usize)> = None; // (depth below the top point, top point index)
    for j in 0..pts.len() {
        if labels[j] != 3 {
            continue;
        }
        // The query radius must cover the z separation (the top face is above the stray); the
        // x, y proximity is filtered in the closure.
        grid.for_each_within(&pts, pts[j], 1.3, |i| {
            if labels[i] == 0 && pts[i].z > -0.2 && (pts[i].x - pts[j].x).abs() < 0.25 && (pts[i].y - pts[j].y).abs() < 0.25 {
                let below = pts[i].z - pts[j].z;
                if below > 0.7 && best.is_none_or(|(b, _)| below > b) {
                    best = Some((below, i));
                }
            }
        });
    }
    let a = pts[best.expect("a top-face point with a stray clearly behind it").1];
    let inputs = [FrontInput { points: &pts, normals: &nrm }];
    // View heights at the plate top: ~33, 6, 1.5 and 0.6 mm (fov 45, 300 px high).
    for eye_z in [40.0f32, 7.25, 1.8, 0.72] {
        let eye = Vec3::new(a.x, a.y, eye_z);
        let v = view(eye, Vec3::new(a.x, a.y, 0.0), Vec3::Y, [0.0, 0.0, 400.0, 300.0], 45.0);
        let tvs = front_test(&inputs, &v, 1.0);
        let tv = &tvs[0];
        let (sx, sy, _) = v.project(a).expect("the aim point projects");
        // The brush covers a fixed world radius (0.3 mm) at every zoom.
        let brush = (0.3 / v.mm_per_px((a - eye).length())).clamp(2.0, 150.0);
        let under = |j: usize| {
            let pv = tv.points[j];
            !pv.x.is_nan() && (pv.x - sx).powi(2) + (pv.y - sy).powi(2) <= brush * brush
        };
        // The strays clearly behind the aim point under the brush (at least 0.5 mm below it).
        let strays_under: Vec<usize> = (0..pts.len()).filter(|&j| labels[j] == 3 && pts[j].z <= a.z - 0.6 && under(j)).collect();
        assert!(!strays_under.is_empty(), "strays clearly behind the aim point at eye_z {eye_z}");
        assert!(
            strays_under.iter().all(|&j| !tv.points[j].visible),
            "no stray clearly behind shines through at eye_z {eye_z} ({} under the brush)",
            strays_under.len()
        );
        let mut marks = vec![0u8; pts.len()];
        apply_circle(tv, sx, sy, brush, &mut marks, true, true);
        assert_eq!(
            strays_under.iter().filter(|&&j| marks[j] != 0).count(),
            0,
            "Front only marks no stray clearly behind at eye_z {eye_z}"
        );
        let front_marked = (0..pts.len()).filter(|&i| marks[i] != 0 && labels[i] == 0).count();
        assert!(front_marked >= 1, "the front surface itself is marked at eye_z {eye_z}");
        // Control: Through marks the strays behind.
        let mut marks2 = vec![0u8; pts.len()];
        apply_circle(tv, sx, sy, brush, &mut marks2, false, true);
        assert!(
            strays_under.iter().any(|&j| marks2[j] != 0),
            "Through marks the strays behind at eye_z {eye_z}"
        );
        // Strays under the brush inside the "clearly in front" margin (less than 0.6 mm below the
        // aim point) are not hidden by design; their count is recorded, not asserted.
        let in_margin = (0..pts.len()).filter(|&j| labels[j] == 3 && pts[j].z > a.z - 0.6 && under(j)).count();
        eprintln!(
            "eye_z {eye_z} (view height {:.1} mm, brush {brush:.0} px): {} strays clearly behind under the brush, 0 marked at Front only, front points marked {front_marked}; {in_margin} strays inside the margin",
            2.0 * eye_z * 0.4142,
            strays_under.len()
        );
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
    let tvs = front_test(&inputs, &v, 1.0);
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
        let tvs = front_test(&inputs, &v, 1.0);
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
