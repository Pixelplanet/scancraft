//! Near ties: parts that can be placed in two ways that fit almost equally well (half way round,
//! or turned over onto the wrong face). Align has to find the right one or ask the user; it must
//! never show a wrong one as settled. The scenes of the synthetic scanner are in
//! `crates/scancraft-synth/examples/synth_near_ties.rs`, the real ice scraper in
//! `real_data_scraper.rs`; the words mean the same in all three:
//!
//! - **right**: within 1 degree and 1.5 mm RMS of the truth;
//! - **settled**: Good, the direction check passed, not ambiguous (what the app shows as Good);
//! - **asks**: not settled, and a wrong best placement is flagged ambiguous or Poor;
//! - **offered**: one of the placements the app lets the user step through is right.
//!
//! Hand-built parts and public API only, so the file also builds against older versions.
//!
//! ```text
//! cargo test --release -p scancraft-align --test near_ties -- --nocapture
//! ```

use glam::{Quat, Vec3};
use scancraft_align::cloud::Rng;
use scancraft_align::{align_robust, compose, probe, rigid, Agreement, Candidate, Oriented, PassCloud, Plane, RobustAlignment, RobustConfig, Verdict};
use scancraft_core::Transform;

#[derive(Debug, Clone, Copy)]
struct Outcome {
    error: Agreement,
    verdict: Verdict,
    settled: bool,
    ambiguous: bool,
    offered: bool,
}

impl Outcome {
    fn right(&self) -> bool {
        near(&self.error)
    }

    fn asks(&self) -> bool {
        !self.settled && (self.right() || self.ambiguous || self.verdict == Verdict::Poor)
    }
}

fn near(e: &Agreement) -> bool {
    e.within(1.0, 1.5)
}

/// The placements the app offers (`apps/scancraft/src/alignment.rs::placements`).
fn offers(r: &RobustAlignment, source: &[Oriented]) -> Vec<Transform> {
    let probe = probe(source, 1000);
    let mut others: Vec<&Candidate> = r.candidates.iter().chain(&r.alternatives).filter(|c| c.verdict() != Verdict::Poor).collect();
    others.sort_by(|a, b| b.score().total_cmp(&a.score()));
    let mut kept = vec![r.transform()];
    for c in others {
        if kept.len() < 8 && kept.iter().all(|k| !Agreement::between(k, &c.alignment.transform, &probe).within(1.5, 2.0)) {
            kept.push(c.alignment.transform);
        }
    }
    kept
}

/// Aligns `moving` (given in the target's frame, where it belongs) from a frame of its own.
fn place(name: &str, target: &PassCloud, moving: &PassCloud, own: Transform) -> Outcome {
    let m = own.to_mat4();
    let source = PassCloud { points: moving.points.iter().map(|&(p, n)| (m.transform_point3(p), own.rotation * n)).collect(), views: Vec::new(), support: moving.support.map(|s| s.transformed(&own)) };
    let truth = own.inverse();
    let t0 = std::time::Instant::now();
    let r = align_robust(&source, target, &RobustConfig::default()).expect("aligned");
    let seconds = t0.elapsed().as_secs_f32();
    let points = probe(&source.points, 4000);
    let error = |t: &Transform| Agreement::between(t, &truth, &points);
    let found = Outcome {
        error: error(&r.transform()),
        verdict: r.verdict(),
        settled: r.verdict() == Verdict::Good && r.consistent && !r.ambiguous(),
        ambiguous: r.ambiguous(),
        offered: offers(&r, &source.points).iter().any(|t| near(&error(t))),
    };
    println!(
        "{name}: {:.2} deg / {:.2} mm, {}, {:?}, ambiguous {}, {}, offered {}, {seconds:.2} s",
        found.error.rotation_deg,
        found.error.offset_mm,
        found.verdict.label(),
        r.consistency,
        r.ambiguity.map_or("no".into(), |a| format!("{:.2}", a.ratio)),
        match (found.right(), found.asks()) {
            (true, _) if found.ambiguous => "right but flagged",
            (true, _) => "right",
            (false, true) => "asks",
            _ => "WRONG",
        },
        found.offered
    );
    if std::env::var_os("NEAR_TIES_CANDIDATES").is_some() {
        for c in r.candidates.iter().chain(&r.alternatives) {
            let (e, q) = (error(&c.alignment.transform), &c.alignment.quality);
            println!("    {:7.2} deg {:7.2} mm score {:.4} {:9} overlap {:.3} rmse {:.3} fine {:.3}/{:.3} below {:.3} {:?}", e.rotation_deg, e.offset_mm, c.score(), c.verdict().label(), q.overlap, q.rmse_mm, c.fine.conflict, c.reverse_fine.conflict, q.below_support, c.symmetry);
        }
    }
    found
}

/// Collects surface samples about 0.4 mm apart with Gaussian noise along the normal.
struct Sampler {
    rng: Rng,
    noise_mm: f32,
    points: Vec<Oriented>,
}

impl Sampler {
    fn new(seed: u64, noise_mm: f32) -> Self {
        Sampler { rng: Rng::new(seed), noise_mm, points: Vec::new() }
    }

    /// The rectangle `origin + s a + t b` (s, t in 0..1) facing `n`, where `keep` holds.
    fn face(&mut self, origin: Vec3, a: Vec3, b: Vec3, n: Vec3, keep: impl Fn(Vec3) -> bool) {
        for _ in 0..(a.length() * b.length() / 0.16) as usize {
            let p = origin + a * self.rng.unit() + b * self.rng.unit();
            if keep(p) {
                self.points.push((p + n * (self.noise_mm * self.rng.normal()), n));
            }
        }
    }
}

// ------------------------------------------------------------------- cases 4-6: plate halves

const STICKERS: [(f32, f32); 6] = [(-31.0, 22.0), (-12.0, -18.0), (6.0, 9.0), (18.0, -27.0), (33.0, 14.0), (41.0, -30.0)];

/// The part of the 100 x 80 mm plate of `symmetric_plate.rs` that `keep` leaves: the top with
/// 0.4 mm stickers and the four 4 mm edges.
fn plate(keep: impl Fn(f32) -> bool, seed: u64, stickers: &[(f32, f32)], noise: f32) -> PassCloud {
    let mut rng = Rng::new(seed);
    let mut points: Vec<Oriented> = Vec::new();
    for _ in 0..(100.0 * 80.0 / 0.16) as usize {
        let (x, y) = (-50.0 + rng.unit() * 100.0, -40.0 + rng.unit() * 80.0);
        if keep(x) {
            let proud = stickers.iter().any(|&(sx, sy)| (x - sx).hypot(y - sy) < 5.0);
            points.push((Vec3::new(x, y, if proud { 0.4 } else { 0.0 } + noise * rng.normal()), Vec3::Z));
        }
    }
    for _ in 0..1500 {
        let (t, z) = (rng.unit(), -4.0 * rng.unit());
        for (p, n) in [
            (Vec3::new(-50.0 + 100.0 * t, -40.0, z), -Vec3::Y),
            (Vec3::new(-50.0 + 100.0 * t, 40.0, z), Vec3::Y),
            (Vec3::new(-50.0, -40.0 + 80.0 * t, z), -Vec3::X),
            (Vec3::new(50.0, -40.0 + 80.0 * t, z), Vec3::X),
        ] {
            if keep(p.x) {
                points.push((p, n));
            }
        }
    }
    PassCloud { points, ..Default::default() }
}

fn plate_halves(name: &str, stickers: &[(f32, f32)], noise: f32, seeds: (u64, u64)) -> Outcome {
    let own = rigid(Quat::from_rotation_z(70f32.to_radians()), Vec3::new(12.0, -30.0, 0.0));
    place(name, &plate(|x| x <= 20.0, seeds.0, stickers, noise), &plate(|x| x >= -20.0, seeds.1, stickers, noise), own)
}

/// Case 4 (guard: right before the fix too).
#[test]
fn plate_halves_with_clear_stickers_are_placed_right() {
    let o = plate_halves("plate halves, noise 0.02 mm", &STICKERS, 0.02, (1, 2));
    assert!(o.right() && !o.ambiguous, "{o:?}");
}

/// Case 5 (guard): the noise hides the stickers from the fine comparison.
#[test]
fn plate_halves_with_noisy_stickers_ask_or_are_right() {
    let o = plate_halves("plate halves, noise 0.05 mm", &STICKERS, 0.05, (1, 2));
    assert!(o.right() || o.asks(), "{o:?}");
}

/// Case 6 (guard): without stickers the halves slide along x as they like, so the right placement
/// cannot be expected on the list either.
#[test]
fn plate_halves_without_stickers_ask() {
    let o = plate_halves("plate halves, no stickers", &[], 0.02, (3, 4));
    assert!(o.asks(), "{o:?}");
}

// ------------------------------------------------------------------------ case 7: notched bar

/// A 120 x 40 x 5 mm bar whose corner at +x +y lacks a 12 x 8 mm rectangle: its top and all of
/// its side walls.
fn notched_bar(seed: u64) -> PassCloud {
    notched(seed, Vec3::new(120.0, 40.0, 5.0), 0.05)
}

fn notched(seed: u64, size: Vec3, noise_mm: f32) -> PassCloud {
    let mut s = Sampler::new(seed, noise_mm);
    let (x, y, z) = size.into();
    let at = |px: f32, py: f32, pz: f32| Vec3::new(px - x / 2.0, py - y / 2.0, pz);
    let down = -Vec3::Z * z;
    s.face(at(0.0, 0.0, 0.0), Vec3::X * x, Vec3::Y * y, Vec3::Z, |p| !(p.x > x / 2.0 - 12.0 && p.y > y / 2.0 - 8.0));
    let all = |_: Vec3| true;
    s.face(at(0.0, 0.0, 0.0), Vec3::X * x, down, -Vec3::Y, all);
    s.face(at(0.0, y, 0.0), Vec3::X * (x - 12.0), down, Vec3::Y, all);
    s.face(at(x - 12.0, y - 8.0, 0.0), Vec3::X * 12.0, down, Vec3::Y, all);
    s.face(at(0.0, 0.0, 0.0), Vec3::Y * y, down, -Vec3::X, all);
    s.face(at(x, 0.0, 0.0), Vec3::Y * (y - 8.0), down, Vec3::X, all);
    s.face(at(x - 12.0, y - 8.0, 0.0), Vec3::Y * 8.0, down, Vec3::X, all);
    PassCloud { points: s.points, ..Default::default() }
}

/// Case 7: the same face twice; half way round only the notch differs.
#[test]
fn a_notched_bar_is_placed_right_and_clear() {
    let own = rigid(Quat::from_rotation_z(2.0) * Quat::from_rotation_x(0.2), Vec3::new(35.0, -20.0, 8.0));
    let o = place("notched bar, same face twice", &notched_bar(71), &notched_bar(72), own);
    assert!(o.right(), "{o:?}");
    assert!(!o.ambiguous, "the notch decides it: {o:?}");
}

/// Wider plates in noisy scans: a quarter turn lies flat on half of the plate and fits there as well,
/// but it pushes each scan past an edge that the other has seen.
#[test]
fn a_quarter_turn_does_not_unsettle_a_notched_plate() {
    let own = rigid(Quat::from_rotation_z(2.0) * Quat::from_rotation_x(0.2), Vec3::new(35.0, -20.0, 8.0));
    for (i, (size, noise)) in [((100.0, 60.0, 5.0), 0.05), ((100.0, 60.0, 5.0), 0.15), ((100.0, 50.0, 4.0), 0.15), ((150.0, 100.0, 5.0), 0.15), ((150.0, 100.0, 5.0), 0.25)].into_iter().enumerate() {
        let part = |seed| notched(seed, Vec3::from(size), noise);
        let o = place(&format!("notched plate {size:?} noise {noise}"), &part(171 + 2 * i as u64), &part(172 + 2 * i as u64), own);
        assert!(o.right(), "{o:?}");
        assert!(!o.ambiguous, "{o:?}");
    }
}

// ---------------------------------------------------------------- case 8: a part turned over

const HANDLE: Vec3 = Vec3::new(130.0, 25.0, 12.0);
const BLADE: Vec3 = Vec3::new(60.0, 40.0, 3.0);
/// The blade is this far off the handle's middle line.
const BLADE_OFF: f32 = 10.0;
/// How far down the side a pass sees.
const WALL_SEEN: f32 = 8.0;

/// What a scan of the scraper-like part sees from above (`up` 1) or from below (-1), in the part's
/// frame: a 130 x 25 x 12 mm handle standing on z = 0 with a 60 x 40 x 3 mm blade on its +x end,
/// in the middle of its thickness and 10 mm off to +y. The faces turned to the scanner and the
/// first 8 mm of the side walls, with the table's plane.
/// `thick` is the handle's thickness; `end` says whether the wall of the handle's end beside the
/// blade was seen.
fn scraper_like(up: f32, seed: u64, thick: f32, end: bool) -> PassCloud {
    let mut s = Sampler::new(seed, 0.05);
    let (hx, hy) = (HANDLE.x / 2.0, HANDLE.y / 2.0);
    let (y0, y1) = (BLADE_OFF - BLADE.y / 2.0, BLADE_OFF + BLADE.y / 2.0);
    let mid = thick / 2.0;
    // Heights along the viewing direction, 0 at the middle of the thickness.
    let at = |x: f32, y: f32, h: f32| Vec3::new(x, y, mid + up * h);
    let down = |h: f32| Vec3::Z * (-up * h);
    let seen = |p: Vec3| up * (p.z - mid) >= mid - WALL_SEEN;
    let n = Vec3::Z * up;
    let (top, blade) = (mid, BLADE.z / 2.0);
    // The handle: face, sides, far end, and the end the blade grows out of.
    s.face(at(-hx, -hy, top), Vec3::X * HANDLE.x, Vec3::Y * HANDLE.y, n, |_| true);
    s.face(at(-hx, -hy, top), Vec3::X * HANDLE.x, down(thick), -Vec3::Y, seen);
    s.face(at(-hx, hy, top), Vec3::X * HANDLE.x, down(thick), Vec3::Y, seen);
    s.face(at(-hx, -hy, top), Vec3::Y * HANDLE.y, down(thick), -Vec3::X, seen);
    s.face(at(hx, -hy, top), Vec3::Y * HANDLE.y, down(thick), Vec3::X, |p| end && seen(p) && !(p.y > y0 && (p.z - mid).abs() < blade) && !(p.y > y0 && up * (p.z - mid) < 0.0));
    // The blade: face, and its whole edge.
    let edge = down(BLADE.z);
    s.face(at(hx, y0, blade), Vec3::X * BLADE.x, Vec3::Y * BLADE.y, n, |_| true);
    s.face(at(hx, y0, blade), Vec3::X * BLADE.x, edge, -Vec3::Y, |_| true);
    s.face(at(hx, y1, blade), Vec3::X * BLADE.x, edge, Vec3::Y, |_| true);
    s.face(at(hx + BLADE.x, y0, blade), Vec3::Y * BLADE.y, edge, Vec3::X, |_| true);
    s.face(at(hx, hy, blade), Vec3::Y * (y1 - hy), edge, -Vec3::X, |_| true);
    PassCloud { points: s.points, views: Vec::new(), support: Some(Plane::through(at(0.0, 0.0, -mid), n)) }
}

/// The bottom pass in its own frame: the part turned over on the table, spun and moved.
fn turned_over(name: &str, planes: bool) -> Outcome {
    turned_over_with(name, planes, HANDLE.z, true, (81, 82))
}

fn turned_over_with(name: &str, planes: bool, thick: f32, end: bool, seeds: (u64, u64)) -> Outcome {
    let (mut top, mut bottom) = (scraper_like(1.0, seeds.0, thick, end), scraper_like(-1.0, seeds.1, thick, end));
    if !planes {
        (top.support, bottom.support) = (None, None);
    }
    let over = rigid(Quat::from_rotation_x(std::f32::consts::PI), Vec3::new(0.0, 0.0, thick));
    let own = compose(&rigid(Quat::from_rotation_z(0.9), Vec3::new(17.0, -9.0, 4.0)), &over);
    place(name, &top, &bottom, own)
}

/// Case 8a: both passes know their table.
#[test]
fn a_part_turned_over_on_its_table_is_right_or_offered() {
    let o = turned_over("scraper-like part turned over, table planes", true);
    assert!(o.right() || o.asks(), "{o:?}");
    assert!(o.offered, "the right placement is not on the list: {o:?}");
}

/// Case 8b: no table plane on either (cleaned scans, a union of passes).
#[test]
fn a_part_turned_over_without_table_planes_is_right_or_asks() {
    let o = turned_over("scraper-like part turned over, no planes", false);
    assert!(o.right() || o.asks(), "{o:?}");
}

// ----------------------------------------------------- case 13: a perforated plate turned over

/// One face (z = 0, seen from +z) of a 100 x 80 x 3 mm plate with 3 mm holes every 6 mm and a
/// 10 x 16 mm notch in the middle of its +x edge, with its side walls and the 0.4 mm `stickers`.
/// The outline is the same turned over about x, but not half way round.
fn perforated_plate(seed: u64, stickers: &[(f32, f32)]) -> PassCloud {
    let mut s = Sampler::new(seed, 0.03);
    let (hx, hy, deep, notch) = (50.0, 40.0, -Vec3::Z * 3.0, 8.0);
    let holes: Vec<Vec3> = (-7..=7).flat_map(|i| (-5..=5).map(move |j| Vec3::new(i as f32 * 6.0, j as f32 * 6.0, 0.0))).collect();
    let solid = |p: Vec3| !(p.x > hx - 10.0 && p.y.abs() < notch) && holes.iter().all(|h| h.distance(p) >= 1.5);
    s.face(Vec3::new(-hx, -hy, 0.0), Vec3::X * 2.0 * hx, Vec3::Y * 2.0 * hy, Vec3::Z, solid);
    for (p, _) in &mut s.points {
        if stickers.iter().any(|&(x, y)| (p.x - x).hypot(p.y - y) < 5.0) {
            p.z += 0.4;
        }
    }
    let all = |_: Vec3| true;
    s.face(Vec3::new(-hx, -hy, 0.0), Vec3::X * 2.0 * hx, deep, -Vec3::Y, all);
    s.face(Vec3::new(-hx, hy, 0.0), Vec3::X * 2.0 * hx, deep, Vec3::Y, all);
    s.face(Vec3::new(-hx, -hy, 0.0), Vec3::Y * 2.0 * hy, deep, -Vec3::X, all);
    s.face(Vec3::new(hx, -hy, 0.0), Vec3::Y * 2.0 * hy, deep, Vec3::X, |p| p.y.abs() >= notch);
    s.face(Vec3::new(hx - 10.0, -notch, 0.0), Vec3::Y * 2.0 * notch, deep, Vec3::X, all);
    s.face(Vec3::new(hx - 10.0, notch, 0.0), Vec3::X * 10.0, deep, -Vec3::Y, all);
    s.face(Vec3::new(hx - 10.0, -notch, 0.0), Vec3::X * 10.0, deep, Vec3::Y, all);
    for h in &holes {
        for k in 0..60 {
            let (sin, cos) = (k as f32 * std::f32::consts::TAU / 60.0).sin_cos();
            let n = Vec3::new(-cos, -sin, 0.0);
            let p = *h - n * 1.5 + deep * s.rng.unit() + n * (s.noise_mm * s.rng.normal());
            s.points.push((p, n));
        }
    }
    PassCloud { points: s.points, ..Default::default() }
}

/// Case 13: the two faces share only walls; laid onto each other they overlap almost whole, and only
/// the stickers disagree. The notch rules out the half turn, but it says nothing about which side
/// is up, so it must not make the result look settled.
#[test]
fn a_perforated_plate_turned_over_is_right_or_asks() {
    let over = rigid(Quat::from_rotation_x(std::f32::consts::PI), Vec3::new(0.0, 0.0, -3.0));
    let own = compose(&rigid(Quat::from_rotation_z(0.9), Vec3::new(17.0, -9.0, 4.0)), &over);
    let bottom = perforated_plate(32, &[]);
    let m = over.to_mat4();
    let bottom = PassCloud { points: bottom.points.iter().map(|&(p, n)| (m.transform_point3(p), over.rotation * n)).collect(), ..Default::default() };
    let o = place("perforated plate turned over", &perforated_plate(31, &STICKERS[..3]), &bottom, own);
    assert!(o.right() || o.asks(), "{o:?}");
}

// ------------------------------------- cases 14-17: a rim or a face that one scan did not see

/// The part of the notched bar of case 7 (120 x 40 mm, `thick` mm, a `notch` cut out of its corner
/// at +x +y) that `keep(x, y)` leaves, with 0.4 mm `stickers`.
fn bar_seen(seed: u64, thick: f32, notch: (f32, f32), stickers: &[(f32, f32)], keep: impl Fn(f32, f32) -> bool) -> PassCloud {
    let mut s = Sampler::new(seed, 0.05);
    let (hx, hy, down) = (60.0, 20.0, -Vec3::Z * thick);
    let at = |x: f32, y: f32| Vec3::new(x, y, 0.0);
    let kept = |p: Vec3| keep(p.x, p.y);
    s.face(at(-hx, -hy), Vec3::X * 2.0 * hx, Vec3::Y * 2.0 * hy, Vec3::Z, |p| kept(p) && !(p.x > hx - notch.0 && p.y > hy - notch.1));
    for (p, _) in &mut s.points {
        if stickers.iter().any(|&(x, y)| (p.x - x).hypot(p.y - y) < 4.0) {
            p.z += 0.4;
        }
    }
    s.face(at(-hx, -hy), Vec3::X * 2.0 * hx, down, -Vec3::Y, kept);
    s.face(at(-hx, hy), Vec3::X * (2.0 * hx - notch.0), down, Vec3::Y, kept);
    s.face(at(hx - notch.0, hy - notch.1), Vec3::X * notch.0, down, Vec3::Y, kept);
    s.face(at(-hx, -hy), Vec3::Y * 2.0 * hy, down, -Vec3::X, kept);
    s.face(at(hx, -hy), Vec3::Y * (2.0 * hy - notch.1), down, Vec3::X, kept);
    s.face(at(hx - notch.0, hy - notch.1), Vec3::Y * notch.1, down, Vec3::X, kept);
    PassCloud { points: s.points, ..Default::default() }
}

/// Where the moving scans of cases 14 to 18 are.
fn elsewhere() -> Transform {
    rigid(Quat::from_rotation_z(2.0) * Quat::from_rotation_x(0.2), Vec3::new(35.0, -20.0, 8.0))
}

/// Case 14: each pass misses a patch at the rim, at opposite ends (a clamp or putty moved between
/// the passes). Half way round, patch lies on patch, which must not count as a better outline.
#[test]
fn a_patch_missing_at_opposite_ends_does_not_turn_a_bar() {
    patches_at_opposite_ends(&[((8.0, 6.0), (16.0, 14.0)), ((12.0, 8.0), (20.0, 14.0))]);
}

#[test]
#[ignore = "more sizes of case 14; takes a minute"]
fn more_patches_missing_at_opposite_ends() {
    patches_at_opposite_ends(&[((8.0, 6.0), (9.0, 8.0)), ((8.0, 6.0), (12.0, 10.0)), ((8.0, 6.0), (20.0, 12.0)), ((12.0, 8.0), (24.0, 14.0))]);
}

/// (notch, unseen patch), both width x height.
type Patches = ((f32, f32), (f32, f32));

fn patches_at_opposite_ends(cases: &[Patches]) {
    let mut wrong = Vec::new();
    for &(notch, (w, h)) in cases {
        let target = bar_seen(73, 10.0, notch, &[], |x, y| !(x < -60.0 + w && y > 20.0 - h));
        let source = bar_seen(74, 10.0, notch, &[], |x, y| !(x > 60.0 - w && y < -20.0 + h));
        let o = place(&format!("bar, notch {notch:?}, unseen patches {w} x {h}"), &target, &source, elsewhere());
        // All of them were placed right before the outline had a say.
        if !o.right() {
            wrong.push((notch, w, h, o));
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// Case 14 with stickers: these decide it, and the outline must not raise a doubt.
#[test]
fn stickers_beat_patches_missing_at_opposite_ends() {
    let (notch, w, h) = ((12.0, 8.0), 16.0, 12.0);
    let stickers = [(-35.0, 6.0), (-8.0, -11.0), (14.0, 9.0), (31.0, -5.0)];
    let (mut wrong, mut clear) = (Vec::new(), true);
    for count in [1, 4] {
        let target = bar_seen(73, 10.0, notch, &stickers[..count], |x, y| !(x < -60.0 + w && y > 20.0 - h));
        let source = bar_seen(74, 10.0, notch, &stickers[..count], |x, y| !(x > 60.0 - w && y < -20.0 + h));
        let o = place(&format!("bar, {count} stickers, unseen patches {w} x {h}"), &target, &source, elsewhere());
        if !o.right() {
            wrong.push((count, o));
        }
        clear &= count < 4 || !o.ambiguous;
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
    assert!(clear, "four stickers agree: nothing is left to ask");
}

/// Case 15: one pass lacks a strip along a long edge.
#[test]
fn a_strip_missing_along_one_edge_does_not_turn_a_bar() {
    let o = place("bar, edge strip missing in one pass", &bar_seen(73, 10.0, (12.0, 8.0), &[], |_, _| true), &bar_seen(74, 10.0, (12.0, 8.0), &[], |_, y| y > -16.0), elsewhere());
    assert!(o.right(), "{o:?}");
}

/// Case 16: a piece of the turntable, 50 mm long, was left on both scans at the same place, and the part was
/// turned half round between them, so the pieces lie on each other in the wrong placement.
#[test]
fn a_leftover_of_the_turntable_does_not_settle_a_turned_bar() {
    let mut wrong = Vec::new();
    for depth in [6.0] {
        let scan = |seed: u64, side: f32| {
            let mut scan = bar_seen(seed, 5.0, (12.0, 8.0), &[], |_, _| true);
            let mut s = Sampler::new(seed + 100, 0.05);
            s.face(Vec3::new(-25.0, side * 20.0, -5.0), Vec3::X * 50.0, Vec3::Y * side * depth, Vec3::Z, |_| true);
            scan.points.extend(s.points);
            scan
        };
        let o = place(&format!("bar, leftover turntable 50 x {depth}"), &scan(75, 1.0), &scan(76, -1.0), elsewhere());
        if !(o.right() || o.asks()) {
            wrong.push((depth, o));
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// Case 16 with a block (a marker block, a clamp) that has side walls of its own.
#[test]
fn a_block_left_beside_the_part_does_not_settle_a_turned_bar() {
    blocks_beside_the_part(&[((12.0, 8.0), 6.0), ((4.0, 3.0), -2.0)]);
}

#[test]
#[ignore = "more blocks of case 16; takes a minute"]
fn more_blocks_left_beside_the_part() {
    blocks_beside_the_part(&[((12.0, 8.0), 0.0), ((12.0, 8.0), -2.0), ((4.0, 3.0), 6.0)]);
}

/// (notch, height of the block over the part's top).
fn blocks_beside_the_part(cases: &[((f32, f32), f32)]) {
    let mut wrong = Vec::new();
    for &(notch, height) in cases {
        let scan = |seed: u64, side: f32| {
            let mut scan = bar_seen(seed, 10.0, notch, &[], |_, _| true);
            let mut s = Sampler::new(seed + 100, 0.05);
            let (x, y, top) = (15.0, side * 20.0, height);
            let down = -Vec3::Z * (10.0 + height);
            s.face(Vec3::new(-x, y, top), Vec3::X * 2.0 * x, Vec3::Y * side * 12.0, Vec3::Z, |_| true);
            s.face(Vec3::new(-x, y + side * 12.0, top), Vec3::X * 2.0 * x, down, Vec3::Y * side, |_| true);
            s.face(Vec3::new(-x, y, top), Vec3::Y * side * 12.0, down, -Vec3::X, |_| true);
            s.face(Vec3::new(x, y, top), Vec3::Y * side * 12.0, down, Vec3::X, |_| true);
            scan.points.extend(s.points);
            scan
        };
        let o = place(&format!("bar, notch {notch:?}, block {height:+} mm beside it"), &scan(75, 1.0), &scan(76, -1.0), elsewhere());
        if !(o.right() || o.asks()) {
            wrong.push((notch, height, o));
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// Case 17: a round disc with one flat, a patch at the rim missing on opposite sides.
#[test]
fn patches_missing_at_the_rim_do_not_turn_a_disc() {
    let disc = |seed: u64, keep: &dyn Fn(Vec3) -> bool| {
        let (r, flat, thick) = (40.0f32, 36.0f32, 10.0f32);
        let mut s = Sampler::new(seed, 0.05);
        s.face(Vec3::new(-r, -r, 0.0), Vec3::X * 2.0 * r, Vec3::Y * 2.0 * r, Vec3::Z, |p| p.x.hypot(p.y) < r && p.x < flat && keep(p));
        for _ in 0..(std::f32::consts::TAU * r * thick / 0.16) as usize {
            let a = std::f32::consts::TAU * s.rng.unit();
            let n = Vec3::new(a.cos(), a.sin(), 0.0);
            let p = n * (r + 0.05 * s.rng.normal()) - Vec3::Z * thick * s.rng.unit();
            if p.x < flat && keep(p) {
                s.points.push((p, n));
            }
        }
        let half = (r * r - flat * flat).sqrt();
        s.face(Vec3::new(flat, -half, 0.0), Vec3::Y * 2.0 * half, -Vec3::Z * thick, Vec3::X, keep);
        PassCloud { points: s.points, ..Default::default() }
    };
    let o = place("disc with a flat, unseen patches", &disc(73, &|p| !(p.y > 26.0 && p.x.abs() < 10.0)), &disc(74, &|p| !(p.y < -26.0 && p.x.abs() < 10.0)), elsewhere());
    assert!(o.right(), "{o:?}");
}

/// A 100 x 80 x 12 mm plate without its corner at -x +y, with two blocks and, 25 mm up over its +x
/// end, a shelf `depth` mm deep. `shelf_seen`: the scan has the shelf's top (and nothing of the
/// plate below it); otherwise it has the plate below and nothing of the shelf. The same for a
/// second shelf over the far end.
fn shelf_plate(seed: u64, depth: f32, shelf_seen: bool, second: Option<(f32, bool)>) -> PassCloud {
    let mut s = Sampler::new(seed, 0.05);
    let (hx, hy, down) = (50.0, 40.0, -Vec3::Z * 12.0);
    let at = |x: f32, y: f32, z: f32| Vec3::new(x, y, z);
    let block = |c: (f32, f32), size: (f32, f32), p: Vec3| p.x > c.0 && p.x < c.0 + size.0 && p.y > c.1 && p.y < c.1 + size.1;
    let blocks = [((-40.0, -30.0), (25.0, 15.0), 9.0), ((-5.0, 5.0), (14.0, 25.0), 6.0)];
    let far = second.map_or(0.0, |(d, seen)| if seen { d } else { 0.0 });
    let all = |_: Vec3| true;
    s.face(at(-hx, -hy, 0.0), Vec3::X * 2.0 * hx, Vec3::Y * 2.0 * hy, Vec3::Z, |p| {
        !(p.x < -20.0 && p.y > 10.0) && !blocks.iter().any(|&(c, size, _)| block(c, size, p)) && !(shelf_seen && p.x > hx - depth) && !(p.x < -hx + far && p.y < 10.0)
    });
    s.face(at(-hx, -hy, 0.0), Vec3::X * 2.0 * hx, down, -Vec3::Y, all);
    s.face(at(-20.0, hy, 0.0), Vec3::X * (hx + 20.0), down, Vec3::Y, all);
    s.face(at(-hx, 10.0, 0.0), Vec3::X * 30.0, down, Vec3::Y, all);
    s.face(at(-hx, -hy, 0.0), Vec3::Y * 50.0, down, -Vec3::X, all);
    s.face(at(-20.0, 10.0, 0.0), Vec3::Y * 30.0, down, -Vec3::X, all);
    s.face(at(hx, -hy, 0.0), Vec3::Y * 2.0 * hy, down, Vec3::X, all);
    for ((x, y), (a, b), h) in blocks {
        let up = Vec3::Z * h;
        let shown = |p: Vec3| !(p.x < -hx + far);
        s.face(at(x, y, h), Vec3::X * a, Vec3::Y * b, Vec3::Z, shown);
        s.face(at(x, y, 0.0), Vec3::X * a, up, -Vec3::Y, shown);
        s.face(at(x, y + b, 0.0), Vec3::X * a, up, Vec3::Y, shown);
        s.face(at(x, y, 0.0), Vec3::Y * b, up, -Vec3::X, shown);
        s.face(at(x + a, y, 0.0), Vec3::Y * b, up, Vec3::X, shown);
    }
    if shelf_seen {
        s.face(at(hx - depth, -hy, 25.0), Vec3::X * depth, Vec3::Y * 2.0 * hy, Vec3::Z, all);
        s.face(at(hx - depth, -hy, 25.0), Vec3::Y * 2.0 * hy, -Vec3::Z * 3.0, -Vec3::X, all);
    }
    if far > 0.0 {
        s.face(at(-hx, -hy, 25.0), Vec3::X * far, Vec3::Y * 50.0, Vec3::Z, all);
        s.face(at(-hx + far, -hy, 25.0), Vec3::Y * 50.0, -Vec3::Z * 3.0, Vec3::X, all);
    }
    PassCloud { points: s.points, ..Default::default() }
}

/// Case 18: one pass saw the plate below a shelf from the side and nothing of the shelf, the other
/// has the shelf's top. That is no reason to prefer another placement.
#[test]
fn a_shelf_only_one_pass_saw_does_not_turn_a_plate() {
    shelves_seen_once(&[20.0, 30.0]);
}

#[test]
#[ignore = "a flatter shelf of case 18, which asks; takes a minute"]
fn a_narrow_shelf_only_one_pass_saw_asks() {
    shelves_seen_once(&[10.0]);
}

fn shelves_seen_once(depths: &[f32]) {
    let mut wrong = Vec::new();
    for &depth in depths {
        let o = place(&format!("plate, shelf {depth} mm deep seen once"), &shelf_plate(81, depth, false, None), &shelf_plate(82, depth, true, None), elsewhere());
        // The two deeper ones have to be placed right without a rival. "Uncertain" is allowed: a scan
        // that shows the plate where the other has a shelf is a reason to look.
        if !(o.right() || o.asks()) || depth >= 20.0 && !(o.right() && !o.ambiguous && o.verdict != Verdict::Poor) {
            wrong.push((depth, o));
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// Case 18 with a second shelf that only the *other* pass saw: now each scan has something where
/// the other one shows a bare plate. It may cost the verdict, but not the placement.
#[test]
fn two_shelves_each_seen_once_do_not_turn_a_plate() {
    let mut wrong = Vec::new();
    for depth in [20.0] {
        let o = place(&format!("plate, two shelves {depth} mm deep, each seen once"), &shelf_plate(83, depth, false, Some((depth, true))), &shelf_plate(84, depth, true, Some((depth, false))), elsewhere());
        if !o.right() {
            wrong.push((depth, o));
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// Case 19: the turned-over part of case 8 without the end wall of the handle beside the blade. The
/// fold then looks clean, and nothing used to look any further.
#[test]
fn a_clean_looking_fold_of_a_turned_over_part_asks() {
    clean_folds(&[(12.0, (81, 82), true), (12.0, (91, 92), false)]);
}

#[test]
#[ignore = "more seeds and a thin handle of case 19; takes a minute"]
fn more_clean_looking_folds_ask() {
    clean_folds(&[(12.0, (91, 92), true), (12.0, (101, 102), true), (12.0, (81, 82), false), (5.0, (81, 82), true), (5.0, (91, 92), true)]);
}

/// (thickness of the handle, seeds, whether the scans have table planes). The right placement has to
/// be offered for the thick handle on its table, as in case 8.
fn clean_folds(cases: &[(f32, (u64, u64), bool)]) {
    let mut wrong = Vec::new();
    for &(thick, seeds, planes) in cases {
        let o = turned_over_with(&format!("scraper-like part, {thick} mm, no end wall, seeds {seeds:?}, planes {planes}"), planes, thick, false, seeds);
        if !(o.right() || o.asks()) || planes && thick > 10.0 && !o.offered {
            wrong.push((thick, seeds, planes, o));
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}
