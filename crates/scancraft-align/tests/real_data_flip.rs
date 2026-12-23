//! Flip on real scans: three Revo Scan 6 scans of one flat ice scraper (test set `revo-scraper-v1`,
//! `testdata/README.md`), about 133 x 45 x 12 mm. R1 shows its front, R2 its back, and in R3 it stands
//! on its long edge, so both faces are seen.
//!
//! The reference is the part itself, not Revo's markers: every sticker is on the turntable, the table or
//! a block, and the part was laid down differently for each scan, so the markers are 91 to 180 degrees
//! off the part (`the_markers_do_not_tell_where_the_part_is`). R1 and R2 were each fitted to R3 outside this
//! crate, with a separate search over 216 starts ([`R1_TO_R3`], [`R2_TO_R3`]).
//!
//! ```text
//! SCANCRAFT_ALIGN_DATA=<revo-scraper-v1/list.txt> cargo test --release -p scancraft-align --test real_data_flip -- --ignored --nocapture --test-threads=1
//! ```
//!
//! For a closer look: `SCANCRAFT_FLIP_WAY` (how the part is taken out, a comma list of `cleaned`, `fused`,
//! `cut`, `isolated`; default `cleaned`), `SCANCRAFT_FLIP_ALL=1` (also wrong poses that were fitted first,
//! and each pass onto the two others), `SCANCRAFT_FLIP_PAIR=2-1` (only R3 onto R2; `0-21`: R1 onto R3 and
//! R2), `SCANCRAFT_FLIP_LIST=1` (every fit the tool tried and
//! every other placement it offers).

use std::collections::HashMap;
use std::path::PathBuf;
use std::time::Instant;

use glam::{Quat, Vec3};
use scancraft_align::{align_robust, compose, fit_from, global::refine_fine, half_turn, pass_axes, probe, rigid, Agreement, FitConfig, HandFit, HandFitConfig, HandOutcome, Oriented, PassAxes, PassCloud, Plane, Primitive, RobustConfig, Surface, Verdict};
use scancraft_core::Transform;
use scancraft_fusion::{cut_deletes_its_body, find_table, segment_object_checked, segment_on_table_with_margin, whole_by_default, KnownTable, SegmentConfig, SegmentLabel, SupportPlane};

/// R3 <- R1 and R3 <- R2: quaternion (x, y, z, w) and translation, mm.
const R1_TO_R3: ([f32; 4], [f32; 3]) = ([0.527_124_6, 0.053_515_4, 0.073_321_5, 0.844_925_8], [-82.4155, 249.9142, 148.2600]);
const R2_TO_R3: ([f32; 4], [f32; 3]) = ([-0.736_897_2, 0.057_084_0, 0.038_424_5, 0.672_493_5], [-43.7012, -311.8691, 231.7669]);

/// The same from Revo's markers, which lie on each other within 0.2 mm RMS there: the pose of the
/// turntable, not of the part.
const R1_TO_R3_MARKERS: ([f32; 4], [f32; 3]) = ([-0.222_478_7, -0.036_359_7, -0.054_122_8, 0.972_754_8], [4.1920, -86.0202, -80.4084]);
const R2_TO_R3_MARKERS: ([f32; 4], [f32; 3]) = ([-0.034_263_9, 0.005_270_6, -0.050_030_4, 0.998_145_9], [-28.4197, -8.8455, -66.3065]);

/// A click on R1's turntable, clear of the part and the stickers: the turntable's top is not found by
/// itself once the table is gone (in R2 and R3 it is).
const R1_TURNTABLE: Vec3 = Vec3::new(72.25, -43.25, 288.12);

/// A result this close to the reference is right.
const RIGHT_DEG: f32 = 1.0;
const RIGHT_MM: f32 = 1.5;

const AXES: [&str; 3] = ["long", "middle", "short"];

fn files() -> Option<HashMap<String, PathBuf>> {
    let root = PathBuf::from(std::env::var_os("SCANCRAFT_ALIGN_DATA")?);
    let text = std::fs::read_to_string(&root).ok()?;
    let base = root.parent()?.to_path_buf();
    let files: HashMap<String, PathBuf> = text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')).filter_map(|l| l.split_once('=')).map(|(k, v)| (k.trim().to_string(), base.join(v.trim()))).collect();
    ["R1", "R2", "R3", "R3_fused"].iter().all(|k| files.contains_key(*k)).then_some(files)
}

fn load(path: &std::path::Path) -> Vec<Oriented> {
    let scan = scancraft_io::import_scan(path).expect("import");
    let normals = scan.normals.as_ref().expect("normals");
    scan.points.iter().zip(normals).map(|(p, n)| (Vec3::from(*p), Vec3::from(*n).normalize_or_zero())).filter(|(p, n)| p.is_finite() && n.length_squared() > 0.5).collect()
}

fn pose((rotation, translation): ([f32; 4], [f32; 3])) -> Transform {
    rigid(Quat::from_array(rotation), Vec3::from(translation))
}

/// How the part is taken out of a scan.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Way {
    /// Import Scan, nothing cleaned: the automatic isolation (`isolation.rs`, `segment`).
    Isolated,
    /// Plane Cut where it starts by itself, then its isolation (`plane_cut.rs`), this many times: the
    /// first takes the table away, the second the turntable the part lies on.
    Cut(u32),
    /// Plane Cut on the flat spot the user clicks (Pick Surface).
    Picked(Vec3),
}

/// Points and normals apart.
fn split(points: &[Oriented]) -> (Vec<Vec3>, Vec<Vec3>) {
    points.iter().copied().unzip()
}

/// The scan as Align sees it in the app: its object, with its table.
fn object(points: &[Oriented], way: Way) -> PassCloud {
    let config = SegmentConfig::default();
    let few = |kept: usize, of: usize| kept < 200 || (kept as f32) < 0.05 * of as f32;
    let kept = |points: &[Oriented], labels: &[SegmentLabel]| -> Vec<Oriented> { points.iter().zip(labels).filter(|(_, l)| **l == SegmentLabel::Object).map(|(p, _)| *p).collect() };
    let as_plane = |s: SupportPlane| Plane::through(s.point, s.normal);
    let cloud = |points: Vec<Oriented>, support| PassCloud { points, views: Vec::new(), support };
    const MARGIN: f32 = 0.5;
    let cut = |plane: SupportPlane| -> PassCloud {
        let table = KnownTable::around(plane, MARGIN, points.iter().map(|p| p.0));
        let above: Vec<Oriented> = points.iter().filter(|p| plane.height_of(p.0) >= MARGIN).copied().collect();
        let (positions, normals) = split(&above);
        let (seg, _) = segment_on_table_with_margin(&positions, Some(&normals), &config, None, &table);
        let part = kept(&above, &seg.labels);
        cloud(if few(part.len(), above.len()) { above } else { part }, Some(as_plane(plane)))
    };
    let (positions, normals) = split(points);
    match way {
        Way::Isolated => {
            let checked = segment_object_checked(&positions, Some(&normals), &config, None, None);
            let part = kept(points, &checked.segmentation.labels);
            if few(part.len(), points.len()) || whole_by_default(checked.unsure, part.len(), points.len()) {
                return cloud(points.to_vec(), None);
            }
            cloud(part, checked.segmentation.support.map(as_plane))
        }
        Way::Cut(times) => {
            let found = find_table(&positions, Some(&normals), &config, Some(Vec3::Z)).filter(|f| !cut_deletes_its_body(&positions, Some(&normals), &f.plane, MARGIN));
            let first = cut(found.expect("a table").plane);
            if times > 1 { object(&first.points, Way::Cut(times - 1)) } else { first }
        }
        Way::Picked(click) => {
            let surface = Surface::new(points.to_vec());
            let Some(Primitive::Plane { point, normal }) = surface.fit_plane(click, &FitConfig { tolerance_mm: 0.3, normal_deg: 25.0 }).map(|f| f.primitive) else { panic!("no flat spot at {click}") };
            // Towards the scanner, which stood above the table.
            let (_, near) = surface.nearest(click).expect("a point");
            assert!(near < 2.0, "no point at {click}");
            let up = normals.iter().zip(&positions).filter(|(_, p)| p.distance(click) < 5.0).map(|(n, _)| *n).sum::<Vec3>();
            cut(SupportPlane { point, normal: if normal.dot(up) < 0.0 { -normal } else { normal } })
        }
    }
}

struct Pass {
    name: String,
    cloud: PassCloud,
    /// Points on the part, to measure errors on.
    on_part: Vec<Vec3>,
    /// R3 <- pass.
    truth: Transform,
}

struct Setup {
    passes: Vec<Pass>,
}

impl Setup {
    /// The scans `keys` (R1 first, then R2 and R3, raw or fused) with their part taken out.
    fn load(files: &HashMap<String, PathBuf>, keys: [(&str, Way); 3]) -> Setup {
        let part = pass_axes(&PassCloud { points: load(&files["R3_fused"]), ..Default::default() }).expect("the cropped part's box");
        let truths = [pose(R1_TO_R3), pose(R2_TO_R3), Transform::default()];
        let passes = keys
            .iter()
            .zip(truths)
            .map(|((key, way), truth)| {
                let raw = load(&files[*key]);
                let cloud = object(&raw, *way);
                let near = |p: Vec3| (0..3).all(|k| (truth.transform_point3(p) - part.centre).dot(part.axes[k]).abs() <= 0.5 * part.size_mm[k] + 4.0);
                let inside: Vec<Oriented> = cloud.points.iter().filter(|p| near(p.0)).copied().collect();
                let clutter = 1.0 - inside.len() as f32 / cloud.points.len().max(1) as f32;
                eprintln!("{key} {way:?}: {} of {} points kept, {:.1} % not on the part, table {}", cloud.points.len(), raw.len(), 100.0 * clutter, if cloud.support.is_some() { "known" } else { "none" });
                Pass { name: (*key).into(), on_part: probe(&inside, 3000), cloud, truth }
            })
            .collect();
        Setup { passes }
    }

    /// `to <- from`.
    fn truth(&self, from: usize, to: usize) -> Transform {
        compose(&self.passes[to].truth.inverse(), &self.passes[from].truth)
    }

    fn error(&self, from: usize, to: usize, t: &Transform) -> Agreement {
        Agreement::between(t, &self.truth(from, to), &self.passes[from].on_part)
    }

    /// The passes `targets` in the frame of the first of them, placed right.
    fn model(&self, targets: &[usize]) -> Vec<PassCloud> {
        targets.iter().map(|&k| scancraft_align::quality::moved(&self.passes[k].cloud, &self.truth(k, targets[0]))).collect()
    }
}

fn right(a: &Agreement) -> bool {
    a.within(RIGHT_DEG, RIGHT_MM)
}

fn show(a: &Agreement) -> String {
    format!("{:6.2} deg {:6.2} mm", a.rotation_deg, a.offset_mm)
}

/// The word the app shows for the first placement of a Flip result (`alignment.rs`, `checked_verdict`;
/// `app.rs`, `AlignPreview::verdict`): never Good without a fit or with a rival.
fn word(r: &HandFit) -> &'static str {
    match &r.fitted {
        None => match r.hand.verdict() {
            Verdict::Good => Verdict::Fair.label(),
            v => v.label(),
        },
        Some(c) if c.verdict() == Verdict::Good && r.ambiguity.is_some() => Verdict::Fair.label(),
        Some(c) => c.verdict().label(),
    }
}

#[derive(Default, Debug, Clone, Copy)]
struct Tally {
    runs: usize,
    right: usize,
    right_good: usize,
    /// Not right, but the other placement offered first is.
    right_second: usize,
    /// Not right, but one of the other placements offered is.
    right_offered: usize,
    wrong_good: usize,
}

impl Tally {
    fn line(&self, what: &str) -> String {
        format!("{what}: {} runs, {} right first ({} of them Good), {} right as the first other placement and {} among all offered, {} wrong but Good", self.runs, self.right, self.right_good, self.right_second, self.right_offered, self.wrong_good)
    }
}

/// One use of the tool: the pass `from` stands at `wrong` in the frame of `targets[0]` and is flipped
/// about its box axis `axis` (`app_place.rs`, `fit_job`).
fn flip(s: &Setup, from: usize, targets: &[usize], model: &[PassCloud], own: &PassAxes, wrong: &Transform, axis: usize, what: &str, tally: &mut Tally) {
    let hand = half_turn(wrong, own.axes[axis], own.centre);
    let clock = Instant::now();
    let r = fit_from(&s.passes[from].cloud, model, &hand, Some(wrong), &HandFitConfig::flipped()).expect("enough points");
    let seconds = clock.elapsed().as_secs_f32();
    let error = |t: &Transform| s.error(from, targets[0], t);
    let end = error(&r.fitted.map_or(hand, |c| c.alignment.transform));
    let rival = r.ambiguity.map(|a| (error(&a.rival.alignment.transform), a.ratio));
    let shown = word(&r);
    let (ok, good) = (right(&end), shown == Verdict::Good.label());
    tally.runs += 1;
    tally.right += usize::from(ok);
    tally.right_good += usize::from(ok && good);
    tally.right_second += usize::from(!ok && rival.is_some_and(|(e, _)| right(&e)));
    tally.right_offered += usize::from(!ok && r.rivals.iter().any(|o| right(&error(&o.found.rival.alignment.transform))));
    tally.wrong_good += usize::from(!ok && good);
    let kept = match r.outcome {
        HandOutcome::Fitted => String::new(),
        o => format!(" kept by hand ({o:?})"),
    };
    let q = r.fitted.map_or(r.hand, |c| c);
    eprintln!(
        "  {what} | flip {:6} | start {} -> {} | {shown:9} {:<9}{}{kept}{} | score {:.4} | {seconds:.1} s",
        AXES[axis],
        show(&error(&hand)),
        show(&end),
        if ok { "right" } else { "WRONG" },
        rival.map_or(String::new(), |(e, ratio)| format!(" | ambiguous {ratio:.2}, other placement {}{}", show(&e), if right(&e) { " (right)" } else { "" })),
        if !ok && good { " <<< WRONG BUT GOOD" } else { "" },
        q.score(),
    );
    if std::env::var_os("SCANCRAFT_FLIP_LIST").is_some() {
        for o in &r.rivals {
            eprintln!("        offered {} at {:.2}{}", show(&error(&o.found.rival.alignment.transform)), o.found.ratio, if o.before { " (where it was)" } else { "" });
        }
        for c in std::iter::once(&r.hand).chain(&r.tried) {
            let q = &c.alignment.quality;
            eprintln!(
                "        {} score {:.4} {:9} overlap {:.3}/{:.3} rms {:.3} conflict {:.3} below {:.3}/{:.3} fine {:.2}/{:.2} noise {:.3}/{:.3} at {:.2} mm conflict {:.3}/{:.3} slide {:.1} shell {:?}",
                show(&error(&c.alignment.transform)),
                c.score(),
                c.verdict().label(),
                q.overlap,
                c.reverse.overlap,
                q.rmse_mm,
                q.visibility_conflict,
                q.below_support,
                c.reverse.below_support,
                c.fine.factor(),
                c.reverse_fine.factor(),
                c.fine.noise_mm,
                c.reverse_fine.noise_mm,
                c.fine.tolerance_mm,
                c.fine.conflict,
                c.reverse_fine.conflict,
                q.slide_mm,
                q.shell.map(|w| (w.pairs, w.offset_mm, w.iqr_mm, w.piercing))
            );
        }
    }
}

/// Every pass against `model_of(pass)`, put wrong by half a turn about each axis of its box, then flipped
/// about each axis: the same one (right) and the two others (the user picks the wrong one). `settled`: the
/// wrong pose is first fitted where it is, as Align leaves it.
fn half_turned(s: &Setup, jobs: &[(usize, Vec<usize>)], settled: bool) -> (Tally, Tally) {
    let (mut same, mut other) = (Tally::default(), Tally::default());
    let only = std::env::var("SCANCRAFT_FLIP_PAIR").unwrap_or_default();
    for (from, targets) in jobs {
        if !only.is_empty() && !only.split(',').any(|o| o == format!("{from}-{}", targets.iter().map(|t| t.to_string()).collect::<String>())) {
            continue;
        }
        let model = s.model(targets);
        let own = pass_axes(&s.passes[*from].cloud).expect("axes");
        let truth = s.truth(*from, targets[0]);
        let onto: Vec<&str> = targets.iter().map(|k| s.passes[*k].name.as_str()).collect();
        eprintln!("{} onto {} (box {:.0} x {:.0} x {:.0} mm)", s.passes[*from].name, onto.join(" + "), own.size_mm[0], own.size_mm[1], own.size_mm[2]);
        let joined = PassCloud { points: model.iter().flat_map(|m| m.points.clone()).collect(), ..Default::default() };
        for wrong_axis in 0..3 {
            let mut wrong = half_turn(&truth, own.axes[wrong_axis], own.centre);
            if settled {
                wrong = refine_fine(&s.passes[*from].cloud, &joined, wrong, 1.0).transform;
            }
            for axis in 0..3 {
                let what = format!("wrong about {:6}{}", AXES[wrong_axis], if axis == wrong_axis { " *" } else { "  " });
                flip(s, *from, targets, &model, &own, &wrong, axis, &what, if axis == wrong_axis { &mut same } else { &mut other });
            }
        }
    }
    (same, other)
}

const PAIRS: [(usize, usize); 6] = [(0, 2), (2, 0), (1, 2), (2, 1), (0, 1), (1, 0)];

fn setups(files: &HashMap<String, PathBuf>) -> Vec<(&'static str, Setup)> {
    let pick = std::env::var("SCANCRAFT_FLIP_WAY").unwrap_or_default();
    let pick = if pick.is_empty() { "cleaned".to_string() } else { pick };
    [
        ("cleaned", [("R1", Way::Picked(R1_TURNTABLE)), ("R2", Way::Isolated), ("R3", Way::Cut(2))]),
        ("fused", [("R1", Way::Picked(R1_TURNTABLE)), ("R2_fused", Way::Cut(2)), ("R3_fused", Way::Isolated)]),
        ("cut", [("R1", Way::Cut(1)), ("R2", Way::Isolated), ("R3", Way::Cut(1))]),
        ("isolated", [("R1", Way::Isolated), ("R2", Way::Isolated), ("R3", Way::Isolated)]),
    ]
    .into_iter()
    .filter(|(n, _)| pick.split(',').any(|p| p == *n))
    .map(|(n, keys)| (n, Setup::load(files, keys)))
    .collect()
}

const SKIPPED: &str = "SCANCRAFT_ALIGN_DATA does not name the revo-scraper-v1 scans; skipping";

/// Why the reference is the part itself: Revo's markers of the three scans are one rigid scene, but
/// the part was laid down differently in it, so their transform puts the part 90 degrees off.
#[test]
#[ignore = "needs the Revo scans (SCANCRAFT_ALIGN_DATA)"]
fn the_markers_do_not_tell_where_the_part_is() {
    let Some(files) = files() else { return eprintln!("{SKIPPED}") };
    let (_, s) = setups(&files).swap_remove(0);
    let markers = |key: &str| -> Vec<Vec3> { scancraft_io::read_marker_framework(&files[key].with_file_name("marker_framework.mkf")).expect("markers").iter().map(|m| Vec3::from(m.centre.map(|v| v as f32))).collect() };
    let onto = markers("R3");
    for (from, key, by_markers) in [(0, "R1", pose(R1_TO_R3_MARKERS)), (1, "R2", pose(R2_TO_R3_MARKERS))] {
        let own = markers(key);
        let nearest = |p: Vec3, of: &[Vec3]| of.iter().map(|q| q.distance(p)).fold(f32::INFINITY, f32::min);
        let together = own.iter().filter(|m| nearest(by_markers.transform_point3(**m), &onto) < 1.0).count();
        let to_part = own.iter().map(|m| nearest(*m, &s.passes[from].on_part)).fold(f32::INFINITY, f32::min);
        let off = s.error(from, 2, &by_markers);
        // The reference holds in this crate's own fit too.
        let fit = refine_fine(&s.passes[from].cloud, &s.passes[2].cloud, s.truth(from, 2), 1.0);
        let moved = s.error(from, 2, &fit.transform);
        eprintln!("{key}: {together} of {} markers meet one of R3 within 1 mm, the nearest is {to_part:.1} mm from the part; by the markers the part is {} off; fitted from the reference it moves {}", own.len(), show(&off), show(&moved));
        assert!(together >= 45, "{key}: the markers are one scene");
        assert!(to_part > 3.0, "{key}: no marker is on the part");
        assert!(off.rotation_deg > 80.0, "{key}: {off:?}");
        assert!(moved.within(0.2, 0.2), "{key}: {moved:?}");
    }
}

/// The tool from a pass put exactly half a turn wrong: the right axis finds the place again, and the
/// wrong one never reads Good. (R1 and R2 have little more than their edges in common, so a right flip
/// between those two may end a little over the limit.)
#[test]
#[ignore = "needs the Revo scans (SCANCRAFT_ALIGN_DATA)"]
fn flip_from_a_half_turn_about_each_axis() {
    let Some(files) = files() else { return eprintln!("{SKIPPED}") };
    let everything = std::env::var_os("SCANCRAFT_FLIP_ALL").is_some();
    for (name, s) in setups(&files) {
        let pairs: Vec<(usize, Vec<usize>)> = PAIRS.iter().map(|&(a, b)| (a, vec![b])).collect();
        let third: Vec<(usize, Vec<usize>)> = vec![(0, vec![2, 1]), (1, vec![2, 0]), (2, vec![0, 1])];
        let mut runs = vec![("pairs", &pairs, false)];
        if everything {
            runs.extend([("pairs", &pairs, true), ("the third onto two placed right", &third, false), ("the third onto two placed right", &third, true)]);
        }
        for (what, jobs, settled) in runs {
            eprintln!("\n== {name}, {what}, {}", if settled { "wrong pose fitted first" } else { "wrong pose as turned" });
            let (same, other) = half_turned(&s, jobs, settled);
            eprintln!("{}", same.line(&format!("TALLY {name}, {what}, settled {settled}, right axis")));
            eprintln!("{}", other.line(&format!("TALLY {name}, {what}, settled {settled}, wrong axis")));
            if name == "cleaned" {
                assert_eq!(same.wrong_good + other.wrong_good, 0, "a wrong placement reads Good");
                assert!(10 * same.right >= 8 * same.runs, "{same:?}");
            }
        }
    }
}

/// The pass stood right and is flipped away about each axis: every result is wrong, none may read Good.
#[test]
#[ignore = "needs the Revo scans (SCANCRAFT_ALIGN_DATA)"]
fn a_flip_of_a_pass_that_stands_right_is_never_good() {
    let Some(files) = files() else { return eprintln!("{SKIPPED}") };
    for (name, s) in setups(&files) {
        let mut tally = Tally::default();
        for (from, to) in PAIRS {
            let own = pass_axes(&s.passes[from].cloud).expect("axes");
            eprintln!("{} onto {}", s.passes[from].name, s.passes[to].name);
            for axis in 0..3 {
                flip(&s, from, &[to], &s.model(&[to]), &own, &s.truth(from, to), axis, "stood right", &mut tally);
            }
        }
        eprintln!("{}", tally.line(&format!("TALLY {name}, stood right")));
        assert_eq!((tally.right, tally.wrong_good), (0, 0), "{name}: {tally:?}");
    }
}

/// The tool from where Align Pass leaves the pass, when that is wrong.
#[test]
#[ignore = "needs the Revo scans (SCANCRAFT_ALIGN_DATA)"]
fn flip_from_where_align_puts_the_pass() {
    let Some(files) = files() else { return eprintln!("{SKIPPED}") };
    for (name, s) in setups(&files) {
        let mut tally = Tally::default();
        for (from, to) in PAIRS {
            let (source, target) = (&s.passes[from], &s.passes[to]);
            let clock = Instant::now();
            let found = match align_robust(&source.cloud, &target.cloud, &RobustConfig::default()) {
                Ok(r) => r,
                Err(e) => {
                    eprintln!("{name}: {} -> {}: Align Pass finds nothing ({e})", source.name, target.name);
                    continue;
                }
            };
            let t = found.transform();
            let end = s.error(from, to, &t);
            let own = pass_axes(&source.cloud).expect("axes");
            // The turn from the found pose to the right one, in the pass's frame, and the box axis nearest to it.
            let (axis, angle) = compose(&t.inverse(), &s.truth(from, to)).rotation.to_axis_angle();
            let angle = angle.to_degrees().min(360.0 - angle.to_degrees());
            let nearest = (0..3).max_by(|a, b| own.axes[*a].dot(axis).abs().total_cmp(&own.axes[*b].dot(axis).abs())).unwrap_or(0);
            let others: Vec<String> = found.candidates.iter().chain(&found.alternatives).filter(|c| right(&s.error(from, to, &c.alignment.transform))).map(|c| format!("{:.4} {}", c.score(), c.verdict().label())).collect();
            eprintln!(
                "{name}: {} -> {}: Align Pass {} {} {}, consistent {}, ambiguous {:?}, {:.1} deg about an axis {:.1} deg from the {} one, score {:.4}, scatter {:.3}/{:.3} mm, wall {:?}, right ones among all it found: {:?} ({:.0} s)",
                source.name,
                target.name,
                show(&end),
                found.verdict().label(),
                if right(&end) { "right" } else { "WRONG" },
                found.consistent,
                found.ambiguity.map(|a| (a.ratio, show(&s.error(from, to, &a.rival.alignment.transform)))),
                angle,
                own.axes[nearest].dot(axis).abs().min(1.0).acos().to_degrees(),
                AXES[nearest],
                found.best.score(),
                found.best.fine.noise_mm,
                found.best.reverse_fine.noise_mm,
                found.best.through_wall.map(|w| w.thickness_mm),
                others,
                clock.elapsed().as_secs_f32()
            );
            if right(&end) {
                continue;
            }
            for k in 0..3 {
                flip(&s, from, &[to], &s.model(&[to]), &own, &t, k, if k == nearest && angle > 150.0 { "from Align *" } else { "from Align  " }, &mut tally);
            }
        }
        eprintln!("{}", tally.line(&format!("TALLY {name}, from where Align Pass put it, all axes")));
        if name == "cleaned" {
            assert_eq!(tally.wrong_good, 0, "a wrong placement reads Good");
        }
    }
}
