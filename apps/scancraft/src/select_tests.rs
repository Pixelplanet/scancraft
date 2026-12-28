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
#[ignore]
fn experiment2() {
    // The speck-cloud-before-a-wall setup on flat_laser_strays: the strays (label 3) lie
    // 0.35-1.14 mm below the plate top (label 0, z ~ 0). A camera under the strays looking up
    // sees the strays in front of the top face.
    let p = pass("flat_laser_strays");
    let labels = p.labels.as_ref().expect("labels");
    let pts = positions(&p);
    let nrm = normals(&p);
    // A stray point near the window centre (the one nearest to x=y=0).
    let seed = (0..pts.len()).filter(|&i| labels[i] == 3).min_by(|&a, &b| (pts[a].x * pts[a].x + pts[a].y * pts[a].y).total_cmp(&(pts[b].x * pts[b].x + pts[b].y * pts[b].y))).expect("a stray");
    let sp = pts[seed];
    eprintln!("seed stray at {sp:?} (index {seed})");
    // The stray points near the seed: their spread across the line.
    let near: Vec<Vec3> = (0..pts.len()).filter(|&i| labels[i] == 3 && pts[i].distance(sp) < 3.0).map(|i| pts[i]).collect();
    eprintln!("{} strays within 3 mm of the seed", near.len());
    if !near.is_empty() {
        let (mut lo, mut hi) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
        for q in &near {
            lo = lo.min(*q);
            hi = hi.max(*q);
        }
        eprintln!("   their bbox {lo:?} .. {hi:?}");
    }
    // The top-face points under the seed (the wall behind).
    let wall: Vec<usize> = (0..pts.len()).filter(|&i| labels[i] == 0 && (pts[i].x - sp.x).abs() < 2.0 && (pts[i].y - sp.y).abs() < 2.0 && pts[i].z > -0.3).collect();
    eprintln!("{} top-face points within 2 mm of the seed's x,y (the wall behind)", wall.len());
    // The stray spacing near the seed (nearest-neighbour distances).
    {
        let grid = NeighbourGrid::new(&pts, 2.0);
        let mut ds: Vec<f32> = (0..pts.len()).filter(|&i| labels[i] == 3 && pts[i].distance(sp) < 4.0).filter_map(|i| grid.nearest_other(&pts, pts[i], 4.0, i).map(|(d, _)| d)).collect();
        ds.sort_by(f32::total_cmp);
        eprintln!("stray nearest-neighbour distances near the seed: n={} min {:.3} med {:.3} max {:.3}", ds.len(), ds[0], ds[ds.len() / 2], ds[ds.len() - 1]);
    }

    // The camera must sit between the table top (z ~ -4) and the strays (z -1.14..-0.35):
    // below the table, the table top itself would hide everything; above the strays, they are
    // behind the camera. Looking up from z = -2.5, the strays are in front of the plate's top
    // face (z ~ 0) and the bottom face and table are behind the camera.
    for (eye_z, rect, fov) in [(-2.5f32, [0.0, 0.0, 400.0, 300.0], 45.0f32), (-2.5, [0.0, 0.0, 800.0, 600.0], 45.0), (-3.5, [0.0, 0.0, 400.0, 300.0], 30.0)] {
        let eye = Vec3::new(sp.x, sp.y, eye_z);
        let target = Vec3::new(sp.x, sp.y, sp.z + 10.0);
        let v = view(eye, target, Vec3::Y, rect, fov);
        let inputs = [FrontInput { points: &pts, normals: &nrm }];
        let t0 = std::time::Instant::now();
        let tvs = front_test(&inputs, &v, 1.0);
        let build_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let tv = &tvs[0];
        let (sx, sy, _) = v.project(sp).expect("the seed projects");
        let d = (sp - eye).length();
        eprintln!("eye_z {eye_z} rect {:?} fov {fov}: front_test {:.0} ms, seed at screen ({sx:.1}, {sy:.1}), mm/px {:.4}, view height {:.2} mm", rect, build_ms, v.mm_per_px(d), 2.0 * d * (fov * 0.5 * std::f32::consts::PI / 180.0).tan());
        // How many wall (top-face) points fall under each brush, and how many of them are visible.
        for brush in [2.0f32, 4.0, 8.0] {
            let wall_under: Vec<usize> = wall.iter().copied().filter(|&i| {
                let pv = tv.points[i];
                !pv.x.is_nan() && (pv.x - sx).powi(2) + (pv.y - sy).powi(2) <= brush * brush
            }).collect();
            let wall_visible = wall_under.iter().filter(|&&i| tv.points[i].visible).count();
            for front_only in [true, false] {
                let mut marks = vec![0u8; pts.len()];
                let ch = apply_circle(tv, sx, sy, brush, &mut marks, front_only, true);
                let mut by_label = [0usize; 4];
                for (i, m) in marks.iter().enumerate() {
                    if *m != 0 {
                        by_label[labels[i] as usize] += 1;
                    }
                }
                eprintln!("   brush {brush}px front_only={front_only}: marked {} (part {} sticker {} table {} stray {}); wall under {} visible {wall_visible}", ch.marked.len(), by_label[0], by_label[1], by_label[2], by_label[3], wall_under.len());
            }
        }
    }
}

#[test]
#[ignore]
fn experiment3() {
    // The cup: from the front, is every visible point front-facing? And the piece on the marker
    // block of cut_join_table.
    let p = pass("cup_rim_partial");
    let labels = p.labels.as_ref().expect("labels");
    let pts = positions(&p);
    let nrm = normals(&p);
    // The cup from a horizontal camera at mid height: the outer back wall is behind the front
    // wall, and the inside is not visible at all.
    let eye = Vec3::new(0.0, -150.0, 15.0);
    let target = Vec3::new(0.0, 0.0, 15.0);
    let rect = [0.0, 0.0, 800.0, 600.0];
    let v = view(eye, target, Vec3::Z, rect, 45.0);
    let inputs = [FrontInput { points: &pts, normals: &nrm }];
    let tvs = front_test(&inputs, &v, 1.0);
    let tv = &tvs[0];
    // A rectangle over the whole viewport.
    let mut mask = ScreenMask::new(&v);
    mask.rectangle(0.0, 0.0, 800.0, 600.0);
    for front_only in [true, false] {
        let mut marks = vec![0u8; pts.len()];
        let ch = apply_mask(tv, &mask, &mut marks, front_only, true);
        let mut back_facing = 0usize;
        let mut by_label = [0usize; 4];
        let mut back_half = [0usize; 4]; // marked points with y > 10 (the cup's back half)
        for (i, m) in marks.iter().enumerate() {
            if *m == 0 {
                continue;
            }
            by_label[labels[i] as usize] += 1;
            if pts[i].y > 10.0 {
                back_half[labels[i] as usize] += 1;
            }
            let to_eye = (eye - pts[i]).normalize_or_zero();
            if nrm[i].normalize_or_zero().dot(to_eye) < -0.1 {
                back_facing += 1;
            }
        }
        eprintln!("cup front_only={front_only}: marked {} (part {} sticker {} table {}), back-facing {}, back-half (y>10) {:?}", ch.marked.len(), by_label[0], by_label[1], by_label[2], back_facing, back_half);
        // How many cup (label 0) points with y > 10 exist at all (the occluded back wall).
        let back_total = (0..pts.len()).filter(|&i| labels[i] == 0 && pts[i].y > 10.0).count();
        eprintln!("   cup points with y>10 in the pass: {back_total}");
    }

    // The piece on the marker block of cut_join_table.
    let p2 = pass("cut_join_table");
    let labels2 = p2.labels.as_ref().expect("labels");
    let pts2 = positions(&p2);
    let nrm2 = normals(&p2);
    // A block-top point (the block spans x 6..18, y -34..-26, z 3..15).
    let seed2 = (0..pts2.len()).find(|&i| labels2[i] == 2 && (pts2[i] - Vec3::new(12.0, -30.0, 15.0)).length() < 2.0).expect("a block-top point");
    eprintln!("block seed at {:?} (index {seed2})", pts2[seed2]);
    let table = scancraft_fusion::find_table(&pts2, Some(&nrm2), &scancraft_fusion::SegmentConfig::default(), Some(Vec3::Z));
    eprintln!("table found: {}", table.is_some());
    let member: Vec<bool> = match &table {
        Some(t) => pts2.iter().map(|q| t.plane.height_of(*q) >= 0.5).collect(),
        None => vec![true; pts2.len()],
    };
    eprintln!("member points: {} of {}", member.iter().filter(|m| **m).count(), member.len());
    let grid = NeighbourGrid::new(&pts2, LINK_MM);
    let t0 = std::time::Instant::now();
    let piece = connected_piece(&pts2, &member, seed2, LINK_MM, &grid);
    eprintln!("piece: {} points in {:.0} ms", piece.len(), t0.elapsed().as_secs_f64() * 1000.0);
    let mut by_label = [0usize; 4];
    let (mut lo, mut hi) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
    for &i in &piece {
        by_label[labels2[i as usize] as usize] += 1;
        lo = lo.min(pts2[i as usize]);
        hi = hi.max(pts2[i as usize]);
    }
    eprintln!("   labels part {} sticker {} table {} stray {}; bbox {lo:?} .. {hi:?}", by_label[0], by_label[1], by_label[2], by_label[3]);
    // The same click with ALL points as members (no table exclusion): does it flood?
    let all = vec![true; pts2.len()];
    let piece_all = connected_piece(&pts2, &all, seed2, LINK_MM, &grid);
    let mut by_label_all = [0usize; 4];
    for &i in &piece_all {
        by_label_all[labels2[i as usize] as usize] += 1;
    }
    eprintln!("piece with all members: {} points, labels {:?}", piece_all.len(), by_label_all);
}

#[test]
#[ignore]
fn experiment() {
    for name in ["flat_laser_strays", "cut_join_table", "cut_join_shell", "cup_rim_partial", "ball_r15_markers"] {
        let p = pass(name);
        let labels = p.labels.as_ref().expect("labels");
        let pts = positions(&p);
        eprintln!("== {name}: {} points", pts.len());
        for label in 0..4u8 {
            let idx: Vec<usize> = (0..pts.len()).filter(|&i| labels[i] == label).collect();
            if idx.is_empty() {
                continue;
            }
            let (mut lo, mut hi) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
            for &i in &idx {
                lo = lo.min(pts[i]);
                hi = hi.max(pts[i]);
            }
            eprintln!("   label {label}: {} points, bbox {:?} .. {:?}", idx.len(), lo, hi);
        }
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
