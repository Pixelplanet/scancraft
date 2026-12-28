//! AI Object in Clean, from the click to the kept points, with a stand-in for the models that
//! finds an orange object by its colour.

use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use eframe::egui;
use glam::Vec3;
use scancraft_color::RgbKeyframe;
use scancraft_core::{Point3D, RgbImage, Transform};
use scancraft_segment::{FrameMask, FramePrompt, FrameTimings, LostReason, Mask2D, PointLabel, TrackingStatus};

use super::tests::*;
use super::*;
use crate::ai_segment::{AiState, ImagePick, PictureFinder, PictureSession, RunEnd};

const LIMIT: Duration = Duration::from_secs(120);
const SIZE: u32 = 64;

/// Finds what is orange; a click beside it finds nothing.
#[derive(Default)]
pub(super) struct OrangeFinder {
    /// Every look: the picture and its number of clicks (0: followed from the picture before).
    looks: Mutex<Vec<(u64, usize)>>,
    /// Holds every look until it is switched off.
    hold: AtomicBool,
    waiting: AtomicUsize,
    /// The object is gone after so many looks.
    gone_after: Mutex<Option<usize>>,
    fail: AtomicBool,
    warmed: AtomicUsize,
    /// The object has several colours: a click finds only the spot round it, a box all of it.
    colourful: AtomicBool,
    /// The spot found by the last click, followed through the other pictures.
    spot: Mutex<Option<(f32, f32)>>,
}

impl OrangeFinder {
    fn look(&self, id: u64, picture: &RgbImage, clicks: &[(f32, f32, bool)]) -> Result<FrameMask, String> {
        self.waiting.fetch_add(1, Ordering::SeqCst);
        let t0 = Instant::now();
        while self.hold.load(Ordering::SeqCst) && t0.elapsed() < LIMIT {
            std::thread::sleep(Duration::from_millis(2));
        }
        self.waiting.fetch_sub(1, Ordering::SeqCst);
        let earlier = {
            let mut looks = self.looks.lock().unwrap();
            looks.push((id, clicks.len()));
            looks.len() - 1
        };
        if self.fail.load(Ordering::SeqCst) {
            return Err("the graphics card went away".into());
        }
        let orange = |x: u32, y: u32| {
            let at = ((y * picture.width + x) * 3) as usize;
            picture.data[at] > 180 && picture.data[at + 2] < 120
        };
        let on_it = clicks.iter().filter(|c| c.2).all(|c| orange(c.0 as u32, c.1 as u32));
        let gone = !on_it || self.gone_after.lock().unwrap().is_some_and(|n| earlier >= n);
        let spot = *self.spot.lock().unwrap();
        let mut data = vec![0u8; (picture.width * picture.height) as usize];
        if !gone {
            for (i, d) in data.iter_mut().enumerate() {
                let (x, y) = (i as u32 % picture.width, i as u32 / picture.width);
                let found = spot.is_none_or(|(sx, sy)| (x as f32 - sx).abs() < 1.5 && (y as f32 - sy).abs() < 1.5);
                *d = if orange(x, y) && found { 255 } else { 0 };
            }
        }
        let status = if data.contains(&255) { TrackingStatus::Tracked } else { TrackingStatus::Lost { reason: LostReason::EmptyMask } };
        Ok(FrameMask {
            frame_index: id,
            mask: Mask2D { width: picture.width, height: picture.height, data },
            iou_score: 0.97,
            stability_score: 0.96,
            object_score_logit: 5.0,
            status,
            timings: FrameTimings::default(),
        })
    }

    fn wait_for_a_look(&self) {
        let t0 = Instant::now();
        while self.waiting.load(Ordering::SeqCst) == 0 {
            assert!(t0.elapsed() < LIMIT, "no picture was looked at");
            std::thread::sleep(Duration::from_millis(2));
        }
    }
}

struct OrangeSession<'a>(&'a OrangeFinder);

impl PictureSession for OrangeSession<'_> {
    fn reset(&mut self) {}
    fn clicked(&mut self, id: u64, picture: &RgbImage, prompt: &FramePrompt) -> Result<FrameMask, String> {
        // With a box round the object a click beside it does not lose it.
        let clicks: Vec<_> = prompt.points.iter().map(|p| (p.x, p.y, p.positive && prompt.boxes.is_empty())).collect();
        let part = self.0.colourful.load(Ordering::SeqCst) && prompt.boxes.is_empty();
        *self.0.spot.lock().unwrap() = clicks.first().filter(|_| part).map(|c| (c.0, c.1));
        self.0.look(id, picture, &clicks)
    }
    fn follow(&mut self, id: u64, picture: &RgbImage) -> Result<FrameMask, String> {
        self.0.look(id, picture, &[])
    }
}

impl PictureFinder for OrangeFinder {
    fn with_session(&self, _fast: bool, job: &mut dyn FnMut(&mut dyn PictureSession, &str) -> Result<(), RunEnd>) -> Result<(), RunEnd> {
        job(&mut OrangeSession(self), "stand-in")
    }
    fn warm_up(self: Arc<Self>, _fast: bool) {
        self.warmed.fetch_add(1, Ordering::SeqCst);
    }
}

/// A colour picture of [`scene`] taken from the origin along +Y; `object`: whether it is in the
/// picture.
pub(super) fn colour_picture(id: u64, object: bool) -> RgbKeyframe {
    let half = SIZE as f32 / 2.0;
    let camera = Arc::new(scancraft_core::ColorCamera {
        width: SIZE,
        height: SIZE,
        intrinsics: scancraft_core::PinholeIntrinsics { fx: 80.0, fy: 80.0, cx: half, cy: half },
        distortion: [0.0; 5],
        rotation: glam::Mat3::IDENTITY,
        translation: Vec3::ZERO,
    });
    let mut data = Vec::new();
    for i in 0..SIZE * SIZE {
        let (x, y) = (i % SIZE, i / SIZE);
        let inside = (24..40).contains(&x) && (24..40).contains(&y);
        data.extend_from_slice(if inside && object { &[230, 120, 40] } else { &[90, 95, 100] });
    }
    let frame = scancraft_core::ColorFrame { image: RgbImage { width: SIZE, height: SIZE, channels: 3, data }, jpeg: None, timestamp_ms: id * 100, camera: Some(camera.clone()) };
    RgbKeyframe::new(id, &frame, camera, Transform::default(), 50.0, id).unwrap()
}

/// The object's points (in the middle of every picture), points beside it, and two that no
/// picture shows: one behind the object, one out of view.
const OBJECT: usize = 11 * 11;
const BESIDE: usize = 21;
const UNSEEN: usize = 2;

fn scene() -> Vec<Point3D> {
    let mut points: Vec<Point3D> = (-5..=5).flat_map(|x| (-5..=5).map(move |z| Point3D::new([2.0 * x as f32, 200.0, 2.0 * z as f32]).with_normal([0.0, -1.0, 0.0]))).collect();
    points.extend((-10..=10).map(|z| Point3D::new([45.0, 200.0, 2.0 * z as f32]).with_normal([0.0, -1.0, 0.0])));
    points.push(Point3D::new([0.0, 300.0, 0.0]).with_normal([0.0, -1.0, 0.0]));
    points.push(Point3D::new([900.0, 200.0, 0.0]).with_normal([0.0, -1.0, 0.0]));
    assert_eq!(points.len(), OBJECT + BESIDE + UNSEEN);
    points
}

fn add_scene(app: &mut ScanCraftApp, id: u32, pictures: &[bool]) {
    add_fixed_pass(app, id, scene(), Transform::default());
    app.passes.last_mut().unwrap().rgb_keyframes = pictures.iter().enumerate().map(|(i, object)| colour_picture(i as u64 + 1, *object)).collect();
}

/// An app on Clean with the models "installed" and one pass with `pictures`.
pub(super) fn clean_app(pictures: &[bool]) -> (ScanCraftApp, Arc<OrangeFinder>) {
    let mut app = app();
    app.ai_status = ai_ready();
    let finder = Arc::new(OrangeFinder::default());
    app.ai_object.finder = finder.clone();
    add_scene(&mut app, 1, pictures);
    app.stage = Stage::Clean;
    (app, finder)
}

fn on_object() -> ImagePick {
    ImagePick { x: 32.0, y: 32.0, positive: true, corner: None }
}

fn beside() -> ImagePick {
    ImagePick { x: 5.0, y: 5.0, positive: true, corner: None }
}

fn texts(app: &mut ScanCraftApp, draw: impl Fn(&mut ScanCraftApp, &mut egui::Ui)) -> String {
    let ctx = egui::Context::default();
    scancraft_ui::fonts::install(&ctx);
    let mut texts = Vec::new();
    for _ in 0..2 {
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(700.0, 1600.0));
        let out = crate::test_frame::run_ui(&ctx, egui::RawInput { screen_rect: Some(screen), ..Default::default() }, |ui| draw(app, ui));
        texts.clear();
        out.shapes.iter().for_each(|c| collect_shape_text(&c.shape, &mut texts));
    }
    texts.join(" | ")
}

fn card(app: &mut ScanCraftApp) -> String {
    texts(app, |app, ui| {
        ui.set_width(300.0);
        crate::ui_panels::tool_form_for_test(app, ui, Tool::AiSegment)
    })
}

/// The whole card with its title and footer.
fn card_with_footer(app: &mut ScanCraftApp) -> String {
    texts(app, |app, ui| {
        let bounds = ui.max_rect();
        crate::ui_panels::properties(app, &ui.ctx().clone(), bounds);
    })
}

fn state(app: &ScanCraftApp) -> AiState {
    app.ai_picking.as_ref().expect("the tool is open").state()
}

#[test]
fn one_click_is_enough_and_keep_object_deletes_exactly_the_red_points() {
    let (mut app, finder) = clean_app(&[true, true, true]);
    let total = app.passes[0].layer.len();
    app.open_tool(Tool::AiSegment);
    assert_eq!(state(&app), AiState::NeedsClick);
    assert_eq!(app.keep_object_blocked(), Some("Choose the object in the picture first"));
    app.add_ai_pick(on_object());
    assert!(app.keep_object_blocked().is_some_and(|w| w.contains("Wait until all pictures")));
    finish_job(&mut app);

    // No second press: all pictures were checked and the points are marked.
    assert_eq!(state(&app), AiState::Found, "{}", app.status);
    assert_eq!(finder.looks.lock().unwrap().iter().filter(|(_, clicks)| *clicks == 0).count(), 2, "the two other pictures were followed");
    let found = app.ai_picking.as_ref().unwrap().found.as_ref().unwrap();
    assert_eq!((found.kept, found.deleted(), found.unseen), (OBJECT, BESIDE + UNSEEN, UNSEEN));
    assert_eq!((found.found_in, found.pictures), (3, 3));
    for (point, label) in found.layer.iter().zip(&found.labels) {
        assert_eq!(point.is_marked(), *label != PointLabel::Object, "red is what goes: {label:?}");
    }
    let text = card(&mut app);
    for want in ["121 of 144 points", "23 points (red)", "2 of them are in no picture", "3 of 3 pictures"] {
        assert!(text.contains(want), "{want:?} missing: {text}");
    }
    assert!(!app.passes[0].is_cleaned(), "nothing is deleted before Keep Object");
    assert_eq!((app.keep_object_blocked(), app.keep_object_warning()), (None, None));
    assert!(card_with_footer(&mut app).contains("Keep Object"));

    app.run_tool(Tool::AiSegment);
    assert_eq!(app.passes[0].layer.len(), OBJECT);
    assert!(app.passes[0].is_cleaned() && app.passes[0].meta.object_set);
    assert!(app.tool.is_none() && app.ai_picking.is_none());
    assert!(app.status.contains("kept 121 of 144"), "{}", app.status);
    app.undo();
    assert!(!app.passes[0].is_cleaned() && app.passes[0].layer.len() == total && !app.passes[0].meta.object_set);
}

#[test]
fn a_box_voids_the_clicks_before_it_and_a_click_elsewhere_corrects_what_was_found() {
    let (mut app, _) = clean_app(&[true, true, true]);
    app.open_tool(Tool::AiSegment);
    let prompt = |app: &ScanCraftApp, i: usize| app.ai_picking.as_ref().unwrap().build_prompt_for(i).map(|p| (p.points.len(), p.boxes.len()));
    let drawn = ImagePick { x: 20.0, y: 20.0, positive: true, corner: Some([44.0, 44.0]) };
    let mut pick = |picture: usize, p: ImagePick| {
        app.select_ai_picture(picture);
        app.add_ai_pick(p);
        finish_job(&mut app);
        [0, 1, 2].map(|i| prompt(&app, i))
    };
    assert_eq!(pick(0, on_object()), [Some((1, 0)), None, None]);
    // The click may have found only a part: the box in another picture takes its place.
    assert_eq!(pick(2, drawn), [None, None, Some((0, 1))]);
    // A click that finds nothing is taken back, and the result is there again, though the voided
    // click of that picture is still known.
    assert_eq!(pick(0, beside()), [None, None, Some((0, 1))]);
    // "Not this" and a missing part in a picture the object was only followed into: the box of what
    // was found there goes with the click.
    assert_eq!(pick(1, ImagePick { x: 25.0, y: 25.0, positive: false, corner: None }), [None, Some((1, 1)), Some((0, 1))]);
    assert_eq!(pick(0, ImagePick { x: 41.0, y: 30.0, positive: true, corner: None }), [Some((1, 1)), Some((1, 1)), Some((0, 1))]);
    assert_eq!(state(&app), AiState::Found);
    let ai = app.ai_picking.as_ref().unwrap();
    let b = ai.build_prompt_for(0).unwrap().boxes[0];
    assert_eq!((b.x0, b.y0, b.x1, b.y1), (24.0, 24.0, 41.0, 39.0), "grown to hold the click");
    assert!(ai.any_box());
    // Undo goes back step by step: with the box gone the first click counts again.
    for _ in 0..3 {
        app.undo_ai_pick();
        finish_job(&mut app);
    }
    let ai = app.ai_picking.as_ref().unwrap();
    assert!(!ai.any_box() && ai.build_prompt_for(0).is_some_and(|p| p.points.len() == 1 && p.boxes.is_empty()));
    assert!(ai.build_prompt_for(1).is_none() && ai.build_prompt_for(2).is_none());
    assert_eq!(state(&app), AiState::Found);
}

/// The left half of the split view with `events`; the picture is in its middle.
fn picture_frame(app: &mut ScanCraftApp, ctx: &egui::Context, events: Vec<egui::Event>) {
    let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(900.0, 700.0));
    let _ = crate::test_frame::run_ui(ctx, egui::RawInput { screen_rect: Some(screen), events, ..Default::default() }, |ui| {
        crate::ui_ai::ai_segment_panes(app, &ui.ctx().clone(), ui, screen, &mut |_, _, _, _| {});
    });
}

#[test]
fn a_box_finds_all_of_an_object_of_which_a_click_finds_a_part() {
    let (mut app, finder) = clean_app(&[true, true]);
    finder.colourful.store(true, Ordering::SeqCst);
    let mut points = scene();
    points.extend((0..1200).map(|i| Point3D::new([50.0 + (i % 20) as f32 * 0.5, 200.0, (i / 20) as f32]).with_normal([0.0, -1.0, 0.0])));
    let pictures = std::mem::take(&mut app.passes[0].rgb_keyframes);
    app.passes.clear();
    add_fixed_pass(&mut app, 1, points, Transform::default());
    app.passes[0].rgb_keyframes = pictures;
    app.open_tool(Tool::AiSegment);
    app.add_ai_pick(on_object());
    finish_job(&mut app);
    let kept = |app: &ScanCraftApp| app.ai_picking.as_ref().unwrap().found.as_ref().unwrap().kept;
    assert!((1..OBJECT / 4).contains(&kept(&app)), "a part: {}", kept(&app));
    assert!(app.keep_object_warning().is_some_and(|w| w.contains("drag a box round the whole object")), "{:?}", app.keep_object_warning());
    assert!(card(&mut app).contains("drag a box round the whole object"));

    // The box, drawn with the mouse in the picture.
    let ctx = egui::Context::default();
    scancraft_ui::fonts::install(&ctx);
    let (from, to) = (egui::pos2(125.0, 260.0), egui::pos2(325.0, 460.0));
    let button = |pos, pressed| egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
    picture_frame(&mut app, &ctx, vec![]);
    picture_frame(&mut app, &ctx, vec![egui::Event::PointerMoved(from), button(from, true)]);
    picture_frame(&mut app, &ctx, vec![egui::Event::PointerMoved(from + egui::vec2(60.0, 60.0))]);
    picture_frame(&mut app, &ctx, vec![egui::Event::PointerMoved(to)]);
    picture_frame(&mut app, &ctx, vec![button(to, false)]);
    let ai = app.ai_picking.as_ref().unwrap();
    let pick = *ai.prompts[ai.selected].last().unwrap();
    let [x, y] = pick.corner.expect("a box, not a click");
    assert!(pick.x < 24.0 && pick.y < 24.0 && x > 40.0 && y > 40.0 && pick.positive, "round the object, from where the button went down: {pick:?}");
    let prompt = ai.build_prompt_for(ai.selected).unwrap();
    assert!(prompt.points.is_empty() && prompt.boxes.len() == 1, "the box names the object anew: {prompt:?}");
    finish_job(&mut app);
    assert_eq!((kept(&app), app.keep_object_warning()), (OBJECT, None));
    assert!(card(&mut app).contains("Undo Last Box"));

    // A click after the box corrects it, and the last box or click can be taken back.
    app.add_ai_pick(ImagePick { positive: false, ..beside() });
    let ai = app.ai_picking.as_ref().unwrap();
    let prompt = ai.build_prompt_for(ai.selected).unwrap();
    assert_eq!((prompt.points.len(), prompt.boxes.len()), (1, 1));
    finish_job(&mut app);
    app.undo_ai_pick();
    app.undo_ai_pick();
    finish_job(&mut app);
    assert!(!app.ai_picking.as_ref().unwrap().any_box() && kept(&app) < OBJECT / 4, "the first click again");
}

#[test]
fn pictures_without_the_object_have_no_vote_and_the_card_says_when_they_are_most() {
    let (mut app, _) = clean_app(&[true, false, false, true, false]);
    app.open_tool(Tool::AiSegment);
    app.add_ai_pick(on_object());
    finish_job(&mut app);
    let found = app.ai_picking.as_ref().unwrap().found.as_ref().unwrap();
    assert_eq!((found.found_in, found.pictures), (2, 5));
    // Three of five pictures have an empty mask: with their votes the object would be deleted.
    assert_eq!(found.kept, OBJECT);
    let warning = "found in only 2 of 5 pictures";
    assert!(app.keep_object_warning().is_some_and(|w| w.contains(warning)));
    assert_eq!(app.keep_object_blocked(), None, "still possible");
    assert!(card(&mut app).contains(warning));
    // The picture without the object says so.
    app.select_ai_picture(1);
    let view = texts(&mut app, |app, ui| {
        let (ctx, rect) = (ui.ctx().clone(), ui.max_rect());
        crate::ui_ai::ai_segment_panes(app, &ctx, ui, rect, &mut |_, _, _, _| {});
    });
    assert!(view.contains("Picture 2 of 5 · object not found here"), "{view}");
}

#[test]
fn an_object_in_no_picture_cannot_be_kept() {
    let (mut app, finder) = clean_app(&[true, true]);
    // The click finds it, the run through the pictures does not find it again.
    *finder.gone_after.lock().unwrap() = Some(1);
    app.open_tool(Tool::AiSegment);
    app.add_ai_pick(on_object());
    finish_job(&mut app);
    assert_eq!(state(&app), AiState::Found);
    assert_eq!(app.keep_object_blocked(), Some("The object was not found in any picture"));
    assert!(card(&mut app).contains("not found in any picture"));
    app.run_tool(Tool::AiSegment);
    assert!(!app.passes[0].is_cleaned());
}

#[test]
fn a_click_that_finds_nothing_says_so_and_is_taken_back() {
    let (mut app, _) = clean_app(&[true, true]);
    app.open_tool(Tool::AiSegment);
    app.add_ai_pick(beside());
    finish_job(&mut app);
    assert!(app.status.starts_with("Nothing found there"), "{}", app.status);
    assert!(card(&mut app).contains("Nothing found there"));
    assert_eq!(state(&app), AiState::NeedsClick);
    assert!(!app.ai_picking.as_ref().unwrap().any_prompts());
    // "Not this" before anything was found names no object.
    app.add_ai_pick(ImagePick { positive: false, ..beside() });
    assert!(app.busy.is_none() && app.status.starts_with("Choose the object in this picture first"), "{}", app.status);
}

#[test]
fn a_click_during_the_run_starts_it_again_with_all_clicks() {
    let (mut app, finder) = clean_app(&[true; 6]);
    app.open_tool(Tool::AiSegment);
    app.add_ai_pick(on_object());
    all_pictures_begin(&mut app, &finder);
    app.add_ai_pick(ImagePick { x: 5.0, y: 5.0, positive: false, corner: None });
    assert_eq!(state(&app), AiState::Looking);
    finder.looks.lock().unwrap().clear();
    finder.hold.store(false, Ordering::SeqCst);
    finish_job(&mut app);
    assert_eq!(state(&app), AiState::Found);
    let looks = finder.looks.lock().unwrap();
    assert_eq!(looks[1..].iter().filter(|(_, clicks)| *clicks == 2).count(), 2, "the clicked picture with both clicks, alone and in the new run: {looks:?}");
    assert!(looks.len() <= 1 + 1 + 6, "the first run went on: {looks:?}");
}

/// Goes on until the run through all pictures looks at one, and holds it there.
fn all_pictures_begin(app: &mut ScanCraftApp, finder: &OrangeFinder) {
    let t0 = Instant::now();
    while !app.ai_picking.as_ref().unwrap().run.as_ref().is_some_and(|r| r.all) {
        assert!(t0.elapsed() < LIMIT, "{}", app.status);
        // Held from the moment the clicked picture is done, before the run can start.
        if finder.looks.lock().unwrap().len() == 1 {
            finder.hold.store(true, Ordering::SeqCst);
            app.poll_jobs();
        }
        std::thread::sleep(Duration::from_millis(1));
    }
    finder.wait_for_a_look();
    assert!(matches!(state(app), AiState::Checking { done: 0, .. }), "{:?}", state(app));
}

#[test]
fn cancel_closing_and_changing_the_tool_or_the_stage_and_undo_stop_the_run() {
    type Stop = fn(&mut ScanCraftApp);
    let ways: [(&str, Stop); 5] = [
        ("cancel", |app| app.cancel_ai_run()),
        ("close", |app| app.close_tool()),
        ("other tool", |app| app.open_tool(Tool::Outliers)),
        ("undo", |app| app.undo()),
        ("isolate object", |app| app.open_tool(Tool::IsolateObject)),
    ];
    for (way, stop) in ways {
        let (mut app, finder) = clean_app(&[true; 20]);
        // Something to undo.
        app.record_step("Before");
        app.passes[0].name = "Renamed".into();
        app.open_tool(Tool::AiSegment);
        app.add_ai_pick(on_object());
        all_pictures_begin(&mut app, &finder);
        assert!(app.undo_ready(), "{way}: Undo is offered during the run");
        assert_eq!(app.tool_blocked(Tool::Outliers), None, "{way}: so are the other tools");
        stop(&mut app);
        if way == "cancel" {
            assert_eq!(state(&app), AiState::Stopping);
        } else {
            assert!(app.ai_picking.is_none() && app.tool.is_none(), "{way}: the tool is closed");
        }
        finder.hold.store(false, Ordering::SeqCst);
        // The job ends after the picture it was at; what was asked for follows.
        let t0 = Instant::now();
        while app.ai_job_running() {
            assert!(t0.elapsed() < LIMIT);
            app.poll_jobs();
            std::thread::sleep(Duration::from_millis(1));
        }
        assert_eq!(finder.looks.lock().unwrap().len(), 2, "{way}: the run stops after the picture it is at");
        assert!(!app.passes[0].is_cleaned(), "{way}");
        match way {
            "cancel" => {
                assert_eq!(state(&app), AiState::Stopped(RunEnd::Cancelled));
                assert!(app.keep_object_blocked().is_some_and(|w| w.starts_with("Press Try Again")));
                assert!(card(&mut app).contains("Try Again"));
                app.try_ai_again();
                finish_job(&mut app);
                assert_eq!(state(&app), AiState::Found);
            }
            "undo" => assert_eq!(app.passes[0].name, "Scan 1", "the step is undone once the run has ended"),
            "other tool" => assert_eq!(app.tool, Some(Tool::Outliers)),
            "isolate object" => assert!(app.tool == Some(Tool::IsolateObject) && app.object_picking.is_some()),
            _ => assert!(app.tool.is_none() && app.status.contains("nothing was changed"), "{}", app.status),
        }
        finish_job(&mut app);
    }
}

/// A frame of the pass discarded while the tool holds a found object: the tool held a copy of
/// the old points, and Keep Object would write them back. The tool closes instead.
#[test]
fn discarding_a_frame_closes_the_ai_object_tool_on_that_pass() {
    let (mut app, _finder) = clean_app(&[true, true, true]);
    app.open_tool(Tool::AiSegment);
    app.add_ai_pick(on_object());
    finish_job(&mut app);
    assert_eq!(state(&app), AiState::Found, "{}", app.status);
    app.set_frame_discarded(1, 1, true);
    assert!(app.tool.is_none() && app.ai_picking.is_none(), "the tool is closed: {}", app.status);
    assert!(app.keep_object_blocked().is_some(), "no kept result can be applied: {}", app.status);
    finish_job(&mut app);
}

#[test]
fn discarding_a_frame_closes_the_isolate_object_tool_on_that_pass() {
    let (mut app, _finder) = clean_app(&[true, true, true]);
    app.open_tool(Tool::IsolateObject);
    finish_job(&mut app);
    assert!(app.object_picking.is_some() && app.tool == Some(Tool::IsolateObject), "{}", app.status);
    app.set_frame_discarded(1, 1, true);
    assert!(app.tool.is_none() && app.object_picking.is_none(), "the tool is closed: {}", app.status);
    finish_job(&mut app);
}

/// Guard: a discard in another pass changes nothing the open tool holds.
#[test]
fn discarding_a_frame_of_another_pass_leaves_the_tool_open() {
    let (mut app, _finder) = clean_app(&[true, true, true]);
    add_scene(&mut app, 2, &[true, true]);
    app.selection = Some(Node::Pass(1));
    app.open_tool(Tool::AiSegment);
    app.add_ai_pick(on_object());
    finish_job(&mut app);
    assert_eq!(state(&app), AiState::Found, "{}", app.status);
    app.set_frame_discarded(2, 1, true);
    assert!(app.tool == Some(Tool::AiSegment) && app.ai_picking.is_some(), "the tool stays open: {}", app.status);
    assert_eq!(state(&app), AiState::Found);
    finish_job(&mut app);
}

/// The connection pill went around close_tool: the run went on with its picks kept.
#[test]
fn the_connection_pill_closes_the_ai_object_tool_properly() {
    let (mut app, finder) = clean_app(&[true, true, true]);
    app.open_tool(Tool::AiSegment);
    app.add_ai_pick(on_object());
    all_pictures_begin(&mut app, &finder);
    assert!(app.ai_job_running(), "the run is going");
    let visible: Vec<bool> = app.passes.iter().map(|p| p.layer.visible).collect();
    // A click on the connection pill, where it is drawn in the app bar.
    let ctx = egui::Context::default();
    scancraft_ui::fonts::install(&ctx);
    let width = 1440.0;
    let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(width, 900.0));
    let at = egui::pos2(width - 20.0, scancraft_ui::kit::APP_BAR_HEIGHT / 2.0);
    let run = |app: &mut ScanCraftApp, events: Vec<egui::Event>| {
        let input = egui::RawInput { screen_rect: Some(screen), events, ..Default::default() };
        let _ = crate::test_frame::run_ui(&ctx, input, |ui| crate::ui_shell::app_bar(app, ui));
    };
    run(&mut app, vec![]);
    run(&mut app, vec![
        egui::Event::PointerMoved(at),
        egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: true, modifiers: Default::default() },
    ]);
    run(&mut app, vec![egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: false, modifiers: Default::default() }]);
    assert_eq!(app.stage, Stage::Connect, "the pill opens Connect");
    assert!(app.tool.is_none() && app.ai_picking.is_none(), "the pill closes the tool and its picks: {}", app.status);
    assert_eq!(app.passes.iter().map(|p| p.layer.visible).collect::<Vec<_>>(), visible, "the passes are shown as before");
    finder.hold.store(false, Ordering::SeqCst);
    finish_job(&mut app);
}

/// Undo with an empty history had no step to undo, so it had no reason to stop the run.
#[test]
fn undo_with_nothing_to_undo_leaves_the_ai_run_going() {
    let (mut app, finder) = clean_app(&[true; 20]);
    assert!(!app.history.can_undo(), "the history is empty");
    app.open_tool(Tool::AiSegment);
    app.add_ai_pick(on_object());
    all_pictures_begin(&mut app, &finder);
    assert!(app.ai_job_running(), "the run is going");
    app.undo();
    assert!(
        app.ai_job_running() && app.ai_picking.is_some() && app.tool == Some(Tool::AiSegment),
        "undo with an empty history stops the run: {}",
        app.status
    );
    finder.hold.store(false, Ordering::SeqCst);
    finish_job(&mut app);
}

/// A save needs the one job slot the run holds: it is refused with a word, never started and lost.
#[test]
fn a_save_during_the_run_is_refused_and_leaves_nothing_saving() {
    let (mut app, finder) = clean_app(&[true; 6]);
    let dir = temp_dir("ai-object-save");
    app.save_project(dir.join("Part"));
    finish_job(&mut app);
    assert!(!app.dirty(), "{}", app.status);
    app.rename_pass(1, "Renamed");
    app.open_tool(Tool::AiSegment);
    app.add_ai_pick(on_object());
    all_pictures_begin(&mut app, &finder);
    assert_eq!(app.tool_blocked(Tool::SaveProject), Some("Another operation is running"), "Save is grey");
    let ways: [(&str, fn(&mut ScanCraftApp)); 2] = [("save", |app| app.save_button()), ("save and close", |app| app.save_then_close())];
    for (way, save) in ways {
        save(&mut app);
        assert!(app.status.starts_with("Not saved"), "{way}: {}", app.status);
        assert!(!app.save_running() && !app.pending_close, "{way}: nothing waits for a save that never ran");
        assert!(app.ai_job_running() && app.ai_picking.is_some(), "{way}: the search goes on");
    }
    finder.hold.store(false, Ordering::SeqCst);
    finish_job(&mut app);
    assert_eq!(state(&app), AiState::Found);
    assert!(app.dirty());
    app.save_button();
    finish_job(&mut app);
    assert!(!app.dirty() && !app.save_running(), "{}", app.status);
    drop(app);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_failed_run_says_so_in_plain_words_and_can_be_tried_again() {
    let (mut app, finder) = clean_app(&[true, true]);
    finder.fail.store(true, Ordering::SeqCst);
    app.open_tool(Tool::AiSegment);
    app.add_ai_pick(on_object());
    finish_job(&mut app);
    assert!(app.status.starts_with("The AI could not look at the pictures"), "{}", app.status);
    let text = card(&mut app);
    assert!(text.contains("The AI could not look at the pictures") && text.contains("Try Again"), "{text}");
    assert!(!text.contains("graphics card went away"), "the raw reason is under Details: {text}");
    finder.fail.store(false, Ordering::SeqCst);
    app.try_ai_again();
    finish_job(&mut app);
    assert_eq!(state(&app), AiState::Found);
}

#[test]
fn it_starts_on_the_picture_that_shows_the_scan_best_and_warms_the_models_up() {
    let (mut app, finder) = clean_app(&[true, true, true]);
    // Pictures 1 and 3 look past the scan.
    for (i, x) in [(0, 150.0), (2, -150.0)] {
        app.passes[0].rgb_keyframes[i].camera_pose.translation.x = x;
    }
    let dir = temp_dir("ai-object-warm-up");
    (app.ai_status.models_dir, app.ai_status.runtime_dir) = (dir.clone(), dir.clone());
    app.open_tool(Tool::AiSegment);
    assert_eq!(app.ai_picking.as_ref().unwrap().selected, 1);
    assert_eq!(finder.warmed.load(Ordering::SeqCst), 1);
    assert!(card(&mut app).contains("Picture"), "a slider to the others");
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn the_object_chosen_while_scanning_needs_no_click() {
    let (mut app, _) = clean_app(&[true, true, true]);
    let log = crate::capture::CaptureLog::shared();
    log.lock().unwrap().live_masks.push(scancraft_io::live_mask::LiveMaskEvent::Prompt {
        segment: 0,
        frame_index: 2,
        timestamp_ms: 310,
        kind: scancraft_io::live_mask::PromptKind::Include,
        coords: [0.5, 0.5, 0.0, 0.0],
    });
    app.passes[0].meta.capture = Some(log);
    app.open_tool(Tool::AiSegment);
    assert_eq!(app.ai_picking.as_ref().unwrap().selected, 2, "the picture of the choice");
    finish_job(&mut app);
    assert_eq!(state(&app), AiState::Found);
    assert!(!app.passes[0].is_cleaned(), "Keep Object still needs the press");
}

#[test]
fn a_box_drawn_while_scanning_is_the_box_in_clean() {
    let (mut app, _) = clean_app(&[true, true]);
    let log = crate::capture::CaptureLog::shared();
    log.lock().unwrap().live_masks.push(scancraft_io::live_mask::LiveMaskEvent::Prompt {
        segment: 0,
        frame_index: 1,
        timestamp_ms: 210,
        kind: scancraft_io::live_mask::PromptKind::Box,
        coords: [0.25, 0.25, 0.75, 1.0],
    });
    app.passes[0].meta.capture = Some(log);
    app.open_tool(Tool::AiSegment);
    let ai = app.ai_picking.as_ref().unwrap();
    let last = (SIZE - 1) as f32;
    assert_eq!(ai.prompts[ai.selected], [ImagePick { x: 0.25 * last, y: 0.25 * last, positive: true, corner: Some([0.75 * last, last]) }]);
    finish_job(&mut app);
    assert_eq!(state(&app), AiState::Found);
}

#[test]
fn it_works_on_the_selected_pass_and_offers_the_next_one_after_keep_object() {
    let (mut app, _) = clean_app(&[true, true]);
    add_scene(&mut app, 2, &[true, true]);
    add_fixed_pass(&mut app, 3, scene(), Transform::default());
    app.selection = None;
    assert_eq!(app.ai_object_blocked(), Some("Several passes are shown: select the one to work on"));
    app.selection = Some(Node::Pass(2));
    app.open_tool(Tool::AiSegment);
    assert_eq!(app.ai_picking.as_ref().unwrap().pass, 2);
    assert!(app.passes.iter().all(|p| p.layer.visible), "the others stay shown");
    let text = card(&mut app);
    assert!(text.contains("Pass | Scan 2") && text.contains("Only this pass is shown here and changed"), "{text}");
    app.add_ai_pick(on_object());
    finish_job(&mut app);
    app.run_tool(Tool::AiSegment);
    assert_eq!([app.passes[0].layer.len(), app.passes[1].layer.len()], [scene().len(), OBJECT]);
    // Scan 3 has no pictures: Scan 1 is next.
    let toast = app.current_toast().unwrap().to_string();
    assert!(toast.contains("Scan 1 has no object chosen yet"), "{toast}");
    assert_eq!(app.toast_action, Some(ToastAction::NextAiObject(1)));
    app.run_toast_action();
    assert_eq!((app.tool, app.selection), (Some(Tool::AiSegment), Some(Node::Pass(1))));
    assert_eq!(app.ai_picking.as_ref().unwrap().pass, 1);
    app.add_ai_pick(on_object());
    finish_job(&mut app);
    app.run_tool(Tool::AiSegment);
    assert_eq!(app.toast_action, None, "no pass is left");
}

#[test]
fn why_it_cannot_work_comes_before_any_download() {
    let (mut app, _) = clean_app(&[]);
    app.ai_status = ai_not_installed();
    let why = app.tool_blocked(Tool::AiSegment).expect("no pictures");
    assert!(why.contains("no colour pictures") && why.contains("Isolate Object"), "{why}");
    let ribbon = |app: &ScanCraftApp| crate::ui_shell::ribbon_groups(app).into_iter().flat_map(|g| g.buttons).find(|b| b.id == "ai_segment").map(|b| (b.enabled, b.tip.to_string())).unwrap();
    let (enabled, tip) = ribbon(&app);
    assert!(!enabled && tip == why, "{tip}");
    app.tool = Some(Tool::AiSegment);
    let text = card(&mut app);
    assert!(text.contains(why) && !text.contains("Install AI Models"), "{text}");
    // A pass it can work on: now the download is offered.
    app.passes[0].rgb_keyframes = vec![colour_picture(1, true)];
    assert_eq!(app.tool_blocked(Tool::AiSegment), None);
    assert_eq!(app.keep_object_blocked(), Some("Install the AI models first"));
    assert!(card(&mut app).contains("Install AI Models…"));
    // Installed while the card is open: the tool goes on by itself.
    app.ai_status = ai_ready();
    app.poll_jobs();
    assert_eq!(app.ai_picking.as_ref().map(|ai| ai.pass), Some(1));
}

#[test]
fn clean_names_ai_object_where_the_shape_does_not_decide() {
    let (mut app, _) = clean_app(&[true]);
    let hints = texts(&mut app, |app, ui| {
        let room = ui.max_rect();
        crate::ui_dock::dock(app, ui, room);
    });
    assert!(hints.contains("Isolate Object or AI Object"), "{hints}");
    let isolate = |app: &mut ScanCraftApp| texts(app, |app, ui| crate::ui_panels::tool_form_for_test(app, ui, Tool::IsolateObject));
    assert!(app.wait_for_proposal(LIMIT));
    let mut mask = (*crate::isolation::cached_matching(&app.passes[0].mask).expect("isolated on Clean")).clone();
    app.open_tool(Tool::IsolateObject);
    finish_job(&mut app);
    assert!(!isolate(&mut app).contains("AI Object"), "a clear shape needs no hint");
    (mask.unsure, mask.fallback) = (Some(scancraft_fusion::Unsure::CloseCall), false);
    app.passes[0].mask = crate::isolation::cache_with(Some(Arc::new(mask)), None, false);
    let text = isolate(&mut app);
    assert!(text.contains("AI Object finds it in the colour pictures") && text.contains("Use AI Object"), "{text}");
}

/// The always visible words of Clean's tool, its picture view, the ribbon and the dialog.
#[test]
fn only_details_and_the_licence_texts_speak_of_the_engine() {
    let (mut app, _) = clean_app(&[true, true]);
    app.ai_status.live_models_ready = true;
    let form = card_with_footer;
    let mut seen = vec![form(&mut app)];
    app.open_tool(Tool::AiSegment);
    seen.push(form(&mut app));
    app.add_ai_pick(on_object());
    seen.push(form(&mut app));
    finish_job(&mut app);
    seen.push(form(&mut app));
    seen.push(texts(&mut app, |app, ui| {
        let (ctx, rect) = (ui.ctx().clone(), ui.max_rect());
        crate::ui_ai::ai_segment_panes(app, &ctx, ui, rect, &mut |_, _, _, _| {});
    }));
    seen.push(app.status.clone());
    for stage in [Stage::Scan, Stage::Clean] {
        app.stage = stage;
        for b in crate::ui_shell::ribbon_groups(&app).into_iter().flat_map(|g| g.buttons).filter(|b| b.id.starts_with("ai_")) {
            assert_eq!((b.label, b.icon), (crate::ai_object::NAME, crate::ai_object::ICON));
            assert!(scancraft_ui::icons::exists(b.icon), "the icon is drawn");
            seen.push(b.tip.to_string());
        }
    }
    app.stage = Stage::Scan;
    seen.push(texts(&mut app, crate::ui_ai::scan_live_ai_controls));
    // Every state of the choice on Scan: card, dock and what the Camera View and the alert say.
    simulator(&mut app, scancraft_driver::mock::MockMotion::default());
    app.settings.live_ai_segment = true;
    app.sync_live_ai_setting();
    app.scan_config.color_texture = true;
    app.previewing = true;
    use crate::live_ai::LivePhase;
    for phase in [LivePhase::Off, LivePhase::NeedsClick, LivePhase::Locking, LivePhase::Tracking, LivePhase::Lost, LivePhase::Lagging, LivePhase::NoColour, LivePhase::NoDepth, LivePhase::Unavailable("SAM 2.1 512 px".into())] {
        app.live_ai.publish_for_test(phase.clone());
        seen.push(texts(&mut app, crate::ui_ai::scan_live_ai_controls));
        seen.extend(app.object_state_line().map(|l| l.0));
        seen.extend(phase.message());
    }
    seen.push(texts(&mut app, |app, ui| crate::ui_ai_choose::setup_row(app, ui, false, 52.0)));
    app.ai_status.live_on_processor = true;
    seen.push(texts(&mut app, crate::ui_ai::scan_live_ai_controls));
    app.previewing = false;
    app.ai_pack_modal = true;
    let dialog = texts(&mut app, |app, ui| crate::ui_ai::ai_pack_modal(app, &ui.ctx().clone()));
    assert!(dialog.contains("AI Models") && dialog.contains("DETAILS"), "{dialog}");
    // What the dialog says above its licence texts.
    seen.push(dialog.split("Before downloading").next().unwrap().replace(crate::ai_pack::DOWNLOAD_SENTENCE, ""));
    for text in &seen {
        for word in ["SAM", "IoU", "stability", "eyframe", "ropagat", "512 px", "1024 px", "mem4", "DirectML", "AI Mask", "AI mask", "AI Segment", "live mask"] {
            assert!(!text.contains(word) || (word == "DirectML" && text.contains("diagnostics notice")), "{word:?} is shown: {text}");
        }
    }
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
        layers = scene.frame.points.into_iter().map(|l| l.points).collect();
    });
    layers
}

/// The ids of the passes whose own points the view draws.
fn shown_pass_ids(app: &mut ScanCraftApp) -> Vec<u32> {
    let layers = view_point_layers(app);
    app.passes.iter().filter(|p| layers.iter().any(|l| Arc::ptr_eq(l, &p.layer.gpu))).map(|p| p.id).collect()
}

/// The visibility flags of the passes, in order.
fn visibility(app: &ScanCraftApp) -> Vec<bool> {
    app.passes.iter().map(|p| p.layer.visible).collect()
}

/// Three passes on Clean: 1 and 2 shown, 3 hidden; pass 1 selected, so AI Object works on it.
fn three_pass_app() -> ScanCraftApp {
    let (mut app, _) = clean_app(&[true, true, true]);
    add_scene(&mut app, 2, &[true, true, true]);
    add_scene(&mut app, 3, &[true, true, true]);
    app.passes[2].layer.visible = false;
    app.selection = Some(crate::model::Node::Pass(1));
    app
}

/// Opens AI Object on pass 1 and finds the object, so the tool is open with a result.
fn open_ai_object(app: &mut ScanCraftApp) {
    app.open_tool(Tool::AiSegment);
    assert_eq!(state(app), AiState::NeedsClick);
    app.add_ai_pick(on_object());
    finish_job(app);
    assert_eq!(state(app), AiState::Found, "{}", app.status);
}

#[test]
fn ai_object_shows_only_its_own_pass_while_it_is_open() {
    // Before anything is found the view draws the pass's own points, and only them.
    let mut app = three_pass_app();
    app.open_tool(Tool::AiSegment);
    assert_eq!(visibility(&app), [true, true, false], "opening the tool changes no visibility");
    let layers = view_point_layers(&mut app);
    assert_eq!(layers.len(), 1, "only one pass is drawn, not the other shown one");
    assert!(Arc::ptr_eq(&layers[0], &app.passes[0].layer.gpu), "it is the AI pass's own points");

    // With a result the view draws what the AI found (red is what goes), still only that pass.
    let mut app = three_pass_app();
    open_ai_object(&mut app);
    assert_eq!(visibility(&app), [true, true, false]);
    let layers = view_point_layers(&mut app);
    assert_eq!(layers.len(), 1);
    let found = &app.ai_picking.as_ref().unwrap().found.as_ref().unwrap().layer;
    assert!(Arc::ptr_eq(&layers[0], found), "the layer is what the AI found");
    for p in &app.passes[1..] {
        assert!(!layers.iter().any(|l| Arc::ptr_eq(l, &p.layer.gpu)), "pass {} is not drawn", p.id);
    }
}

#[test]
fn every_way_out_of_ai_object_leaves_the_passes_as_they_were_shown() {
    // Keep Object.
    let mut app = three_pass_app();
    open_ai_object(&mut app);
    app.run_tool(Tool::AiSegment);
    assert!(app.tool.is_none() && app.ai_picking.is_none());
    assert_eq!(visibility(&app), [true, true, false]);
    assert_eq!(shown_pass_ids(&mut app), [1, 2], "Keep Object: the shown passes are back, the hidden one stays hidden");

    // Cancel (closing the card).
    let mut app = three_pass_app();
    open_ai_object(&mut app);
    app.close_tool();
    assert!(app.tool.is_none() && app.ai_picking.is_none());
    assert_eq!(visibility(&app), [true, true, false]);
    assert_eq!(shown_pass_ids(&mut app), [1, 2], "Cancel");

    // Another tool.
    let mut app = three_pass_app();
    open_ai_object(&mut app);
    app.open_tool(Tool::Outliers);
    assert!(matches!(app.tool, Some(Tool::Outliers)));
    assert!(app.ai_picking.is_none(), "another tool drops the AI picking");
    assert_eq!(visibility(&app), [true, true, false]);
    app.close_tool();
    assert_eq!(shown_pass_ids(&mut app), [1, 2], "another tool");

    // Another stage, as the ribbon does it: the stage changes and a tool of another stage closes.
    let mut app = three_pass_app();
    open_ai_object(&mut app);
    app.stage = Stage::Mesh;
    if app.tool.is_some_and(|t| t.stage() != app.stage && !t.is_file()) {
        app.close_tool();
    }
    assert!(app.tool.is_none() && app.ai_picking.is_none());
    assert_eq!(visibility(&app), [true, true, false]);
    assert_eq!(shown_pass_ids(&mut app), [1, 2], "another stage");

    // Undo, with a step to go back to.
    let mut app = three_pass_app();
    app.record_step("Remove Outliers");
    open_ai_object(&mut app);
    app.undo();
    assert!(app.tool.is_none() && app.ai_picking.is_none(), "undo closes the tool");
    assert_eq!(visibility(&app), [true, true, false]);
    assert_eq!(shown_pass_ids(&mut app), [1, 2], "undo");

    // A tab change: the tool travels with its project, and each tab shows its own passes.
    let mut app = three_pass_app();
    open_ai_object(&mut app);
    app.new_tab();
    assert_eq!(app.active_tab, 1);
    assert!(app.passes.is_empty(), "the new tab is its own project");
    assert!(view_point_layers(&mut app).is_empty(), "the new tab draws no pass of the other project");
    app.switch_tab(0);
    assert_eq!(app.active_tab, 0);
    assert!(matches!(app.tool, Some(Tool::AiSegment)), "the tool travels with its tab");
    assert!(app.ai_picking.is_some());
    assert_eq!(visibility(&app), [true, true, false]);
    assert_eq!(view_point_layers(&mut app).len(), 1, "back on the tab, only the AI pass is drawn");
    app.close_tool();
    assert_eq!(shown_pass_ids(&mut app), [1, 2], "tab change");
}
