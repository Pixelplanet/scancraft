//! Measures `align_all` on seeded synthetic scenes against their known truth, so a change to the
//! graph rules can be counted before and after: how many passes are placed right or wrong, and
//! how many of those the app would show as Good.
//!
//! Four scene families, all built from [`synthetic`] with a seed: thin domes (`dome_<seed>`),
//! trays (`tray_<seed>`), symmetric plates (`plate_<seed>`) and parts with one feature
//! (`feat_<seed>`, a dome with one boss). Each scene has 3-5 passes; the passes that see the
//! bottom face are the inside passes. Every scene is run with each requested reference, and
//! every placed pass is classified against the truth:
//!
//! - right: rotation error at most 0.5 deg and RMS at most 1.2 mm,
//! - wrong: rotation error over 2 deg or RMS over 3 mm,
//! - Good: the verdict the app would show, replicated here from the library's own signals (the
//!   quality against the union of the other placed passes, [`pass_qualities`], never Good when
//!   the pass is ambiguous, contested, uncertain or rests on a wall guess). The app's weak
//!   re-fit flag is not replicated; these scenes have no rim-only overlaps.
//!
//! ```text
//! cargo run --release -p scancraft-align --example align_all_scenes -- [options]
//!   --seeds 1002,1005,1008,1043   scenes to run (default: the four of the equal-evidence finding)
//!   --sample N                    instead: N further scenes, seeds 1101 up, families in turn
//!   --references all|first|inside (default all for --seeds, first+inside for --sample)
//!   --jobs N                      scenes in parallel (default 4)
//!   --thin N                      keep at most N points per pass (for a quicker sample)
//! ```

use std::collections::HashMap;

use glam::{Quat, Vec3};
use rayon::prelude::*;
use scancraft_align::synthetic::{self, SheetKind};
use scancraft_align::{align_all, compose, probe, rigid, rms_displacement_on, rotation_angle, EdgeState, GraphConfig, GraphResult, Oriented, PassCloud, Quality, Verdict};
use scancraft_core::Transform;

struct Scene {
    name: String,
    passes: Vec<PassCloud>,
    /// pass <- part, per pass.
    poses: Vec<Transform>,
    /// The pass sees the bottom face (the inside of the sheet).
    inside: Vec<bool>,
}

/// The face split into `n` strips along x, neighbouring strips overlapping by `overlap` mm.
fn strips(face: &[Oriented], n: usize, overlap: f32) -> Vec<Vec<Oriented>> {
    let (mut x0, mut x1) = (f32::MAX, f32::MIN);
    for (p, _) in face {
        x0 = x0.min(p.x);
        x1 = x1.max(p.x);
    }
    (0..n)
        .map(|i| {
            let a = x0 + (x1 - x0) * i as f32 / n as f32 - overlap;
            let b = x0 + (x1 - x0) * (i + 1) as f32 / n as f32 + overlap;
            face.iter().copied().filter(|(p, _)| p.x >= a && p.x <= b).collect()
        })
        .collect()
}

/// A boss standing on the face near (cx, cy): a cylinder along the local normal, `r` wide and
/// `h` tall, with a cap. One feature breaks the sheet's symmetries.
fn add_boss(face: &mut Vec<Oriented>, cx: f32, cy: f32, r: f32, h: f32, spacing: f32) {
    let Some(&(base, n)) = face.iter().min_by(|a, b| {
        let da = (a.0.x - cx).powi(2) + (a.0.y - cy).powi(2);
        let db = (b.0.x - cx).powi(2) + (b.0.y - cy).powi(2);
        da.total_cmp(&db)
    }) else {
        return;
    };
    let (u, v) = n.any_orthonormal_pair();
    let around = (std::f32::consts::TAU * r / spacing).ceil().max(3.0) as usize;
    let steps = (h / spacing).ceil().max(1.0) as usize;
    for i in 0..around {
        let a = std::f32::consts::TAU * i as f32 / around as f32;
        let out = u * a.cos() + v * a.sin();
        for k in 0..=steps {
            face.push((base + out * r + n * (h * k as f32 / steps as f32), out));
        }
    }
    for k in 0..around {
        let a = std::f32::consts::TAU * k as f32 / around as f32;
        let rr = r * (k % 2) as f32 / 2.0;
        face.push((base + n * h + (u * a.cos() + v * a.sin()) * rr, n));
    }
}

/// A flat rectangular plate, `wall` thick: (top face with the edges, bottom face with the
/// edges). Symmetric under a half turn, which is the point of the family.
fn plate_faces(wall: f32, spacing: f32) -> (Vec<Oriented>, Vec<Oriented>) {
    let (hx, hy) = (80.0f32, 60.0f32);
    let (mut top, mut bottom) = (Vec::new(), Vec::new());
    let (nx, ny) = ((2.0 * hx / spacing) as i32, (2.0 * hy / spacing) as i32);
    for i in 0..=nx {
        for j in 0..=ny {
            let x = -hx + 2.0 * hx * i as f32 / nx as f32;
            let y = -hy + 2.0 * hy * j as f32 / ny as f32;
            top.push((Vec3::new(x, y, wall), Vec3::Z));
            bottom.push((Vec3::new(x, y, 0.0), Vec3::NEG_Z));
        }
    }
    // The four side faces, seen from both sides.
    let nz = (wall / spacing).ceil().max(1.0) as usize;
    for i in 0..=nx.max(ny) {
        let t = i as f32 / nx.max(ny) as f32;
        for (p, n) in [
            (Vec3::new(-hx + 2.0 * hx * t, -hy, 0.0), Vec3::new(0.0, -1.0, 0.0)),
            (Vec3::new(-hx + 2.0 * hx * t, hy, 0.0), Vec3::new(0.0, 1.0, 0.0)),
            (Vec3::new(-hx, -hy + 2.0 * hy * t, 0.0), Vec3::new(-1.0, 0.0, 0.0)),
            (Vec3::new(hx, -hy + 2.0 * hy * t, 0.0), Vec3::new(1.0, 0.0, 0.0)),
        ] {
            for k in 0..=nz {
                let q = p + Vec3::Z * (wall * k as f32 / nz as f32);
                top.push((q, n));
                bottom.push((q, n));
            }
        }
    }
    (top, bottom)
}

/// One scan pass of `face` (in the part frame): the part placed by `pose` (pass <- part) and
/// seen from a ring of views around the placed face's centre.
fn scan(face: &[Oriented], pose: &Transform, seed: u64, elevation: f32, az0: f32) -> PassCloud {
    let centre = face.iter().map(|(p, _)| *p).sum::<Vec3>() / face.len().max(1) as f32;
    let aim = pose.transform_point3(centre);
    let views = synthetic::ring(aim, elevation, az0, az0 + 5.6, 6, 320.0);
    let mut cloud = synthetic::pass(face, pose, &views, 0.06, 1.5, seed);
    // Depth-image normals are off by a few degrees; the tilt also keeps a smooth patch from
    // sliding along itself.
    let mut rng = scancraft_align::cloud::Rng::new(seed + 2);
    for (_, n) in cloud.points.iter_mut() {
        let tilt = Vec3::new(rng.normal(), rng.normal(), rng.normal()) * 4.0f32.to_radians();
        *n = (*n + tilt).normalize();
    }
    cloud
}

/// A scene of `family` with `seed`: 3-5 passes, the bottom-face ones turned over (the inside
/// passes). Whole-face passes overlap fully, so the pairs of one side connect; the two sides
/// meet only through the wall search. `family` is dome, tray, plate or feat.
fn scene(family: &str, seed: u64) -> Scene {
    let wall = 2.5 + (seed % 5) as f32 * 0.6;
    let (top, bottom) = match family {
        "plate" => plate_faces(wall, 2.0),
        "tray" => synthetic::thin_sheet(SheetKind::Tray, wall, 2.0),
        _ => synthetic::thin_sheet(SheetKind::Dome, wall, 2.0),
    };
    let mut top = top;
    if family == "feat" {
        let (bx, by) = (((seed % 7) as f32 - 3.0) * 12.0, ((seed % 5) as f32 - 2.0) * 14.0);
        add_boss(&mut top, bx, by, 8.0, 6.0, 2.0);
    }
    // 3 passes every third seed, 5 every third plus one, 4 otherwise: two views of the top
    // face, two of the bottom face, and for 5 a half strip of the top face besides.
    let n_top = 2 + (seed % 3 == 1) as usize;
    let n_bottom = if seed % 3 == 0 { 1 } else { 2 };
    let mut passes = Vec::new();
    let mut poses = Vec::new();
    let mut inside = Vec::new();
    let turn = |k: usize| 0.35 + 0.13 * k as f32 + 0.07 * (seed % 3) as f32;
    let half = strips(&top, 2, 30.0);
    for i in 0..n_top {
        let face: &[Oriented] = if i == 2 { &half[0] } else { &top };
        let pose = rigid(Quat::from_rotation_z(turn(i)), Vec3::new(25.0 * i as f32, -18.0 - 7.0 * i as f32, 30.0 + 5.0 * i as f32));
        passes.push(scan(face, &pose, seed * 16 + i as u64, 1.0, 0.3 + 0.9 * i as f32));
        poses.push(pose);
        inside.push(false);
    }
    for i in 0..n_bottom {
        // Turned over, as a scan of the inside is.
        let pose = rigid(
            Quat::from_rotation_x(std::f32::consts::PI) * Quat::from_rotation_z(turn(i + n_top)),
            Vec3::new(120.0 - 30.0 * i as f32, -60.0 + 20.0 * i as f32, 40.0 + 8.0 * i as f32),
        );
        passes.push(scan(&bottom, &pose, seed * 16 + 8 + i as u64, 1.1, 0.5 + 0.8 * i as f32));
        poses.push(pose);
        inside.push(true);
    }
    Scene { name: format!("{family}_{seed}"), passes, poses, inside }
}

/// The app's shown verdict for a placed pass, replicated from the library's signals: the
/// quality against the union of the other placed passes, never Good when the pass is ambiguous,
/// contested, uncertain or rests on a wall guess (an unsettled wall or a not-Good quality on
/// its own way to the reference).
fn shown_good(result: &GraphResult, qualities: &HashMap<u32, Quality>, k: usize) -> bool {
    let Some(q) = qualities.get(&(k as u32)) else { return false };
    let mut verdict = q.verdict();
    if verdict == Verdict::Good && result.is_ambiguous(k) {
        verdict = Verdict::Fair;
    }
    if verdict == Verdict::Good && (result.is_contested(k) || result.is_uncertain(k)) {
        verdict = Verdict::Fair;
    }
    if verdict == Verdict::Good && rests_on_wall_guess(result, qualities, k) {
        verdict = Verdict::Fair;
    }
    verdict == Verdict::Good
}

fn rests_on_wall_guess(result: &GraphResult, qualities: &HashMap<u32, Quality>, k: usize) -> bool {
    let mut at = Some(k);
    for _ in 0..=result.poses.len() {
        let Some(j) = at else { break };
        let own_wall = result
            .parents[j]
            .and_then(|p| result.edges.iter().find(|e| e.state == EdgeState::Tree && e.joins(j, p)))
            .and_then(|e| e.through_wall);
        let not_good = qualities.get(&(j as u32)).is_some_and(|q| q.verdict() != Verdict::Good);
        if own_wall.is_some_and(|w| !w.settled()) || not_good {
            return true;
        }
        at = result.parents[j];
    }
    false
}

struct Row {
    scene: String,
    reference: usize,
    pass: usize,
    inside: bool,
    placed: bool,
    rot: f32,
    rms: f32,
    good: bool,
    flags: String,
    seconds: f32,
}

impl Row {
    /// right / wrong / mid by the brief's limits.
    fn class(&self) -> &'static str {
        if !self.placed {
            return "not-placed";
        }
        if self.rot <= 0.5 && self.rms <= 1.2 {
            "right"
        } else if self.rot > 2.0 || self.rms > 3.0 {
            "wrong"
        } else {
            "mid"
        }
    }
}

fn run(scene: &Scene, reference: usize, config: &GraphConfig, debug_edges: bool) -> Vec<Row> {
    let t0 = std::time::Instant::now();
    let result = align_all(&scene.passes, reference, config);
    let seconds = t0.elapsed().as_secs_f32();
    if debug_edges {
        eprintln!("--- {} ref {} ({} passes, {} points each) {:.1}s", scene.name, reference, scene.passes.len(), scene.passes[0].points.len(), seconds);
        for e in &result.edges {
            eprintln!(
                "  edge {}->{} {:?} verdict {:?} consistent {} score {:.3} wall {:?} evidence-state {:?} ov {:.3} rmse {:.3} contact {:.3}",
                e.from, e.to, e.state, e.verdict, e.consistent, e.score, e.through_wall.as_ref().map(|w| w.thickness_mm), e.consistency, e.quality.overlap, e.quality.rmse_mm, e.quality.contact()
            );
        }
        for c in &result.cycles {
            eprintln!("  cycle {:?}: {:?} closed {}", c.passes, c.residual, c.closed);
        }
    }
    let clouds: Vec<(u32, &PassCloud, Option<Transform>)> = scene.passes.iter().enumerate().map(|(k, p)| (k as u32, p, result.poses[k])).collect();
    let qualities: HashMap<u32, Quality> = scancraft_align::pass_qualities(&clouds, 1.5).into_iter().collect();
    (0..scene.passes.len())
        .filter(|&k| k != reference)
        .map(|k| {
            let mut row = Row {
                scene: scene.name.clone(),
                reference,
                pass: k,
                inside: scene.inside[k],
                placed: false,
                rot: 0.0,
                rms: 0.0,
                good: false,
                flags: String::new(),
                seconds,
            };
            let Some(found) = result.poses[k] else {
                row.flags = "not placed".into();
                return row;
            };
            row.placed = true;
            let expected = compose(&scene.poses[reference], &scene.poses[k].inverse());
            let points = probe(&scene.passes[k].points, 2000);
            row.rot = rotation_angle(found.rotation, expected.rotation).to_degrees();
            row.rms = rms_displacement_on(&found, &expected, &points);
            row.good = shown_good(&result, &qualities, k);
            let mut flags = Vec::new();
            if result.is_ambiguous(k) {
                flags.push("ambiguous");
            }
            if result.is_contested(k) {
                flags.push("contested");
            }
            if result.is_uncertain(k) {
                flags.push("uncertain");
            }
            if rests_on_wall_guess(&result, &qualities, k) {
                flags.push("wall-guess");
            }
            if let Some(q) = qualities.get(&(k as u32)) {
                flags.push(match q.verdict() {
                    Verdict::Good => "q=Good",
                    Verdict::Fair => "q=Fair",
                    Verdict::Poor => "q=Poor",
                });
            }
            row.flags = flags.join(",");
            row
        })
        .collect()
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let opt = |name: &str| args.iter().position(|a| a == name).and_then(|i| args.get(i + 1)).cloned();
    let jobs: usize = opt("--jobs").and_then(|v| v.parse().ok()).unwrap_or(4);
    let debug_edges = args.iter().any(|a| a == "--edges");
    let config = GraphConfig::default();
    let mut work: Vec<(Scene, Vec<usize>)> = Vec::new();
    if let Some(n) = opt("--sample").and_then(|v| v.parse::<u64>().ok()) {
        // Further scenes: seeds 1101 up, the four families in turn, two references each (the
        // first pass and the first inside pass).
        let families = ["dome", "tray", "plate", "feat"];
        let references = opt("--references").unwrap_or_else(|| "first+inside".into());
        for i in 0..n {
            let seed = 1101 + i;
            let s = scene(families[i as usize % 4], seed);
            let refs: Vec<usize> = match references.as_str() {
                "all" => (0..s.passes.len()).collect(),
                "inside" => s.inside.iter().enumerate().filter(|(_, &x)| x).map(|(k, _)| k).collect(),
                "first" => vec![0],
                _ => {
                    let mut r = vec![0];
                    if let Some(k) = s.inside.iter().position(|&x| x) {
                        if k != 0 {
                            r.push(k);
                        }
                    }
                    r
                }
            };
            work.push((s, refs));
        }
    } else {
        let seeds = opt("--seeds").unwrap_or_else(|| "1002,1005,1008,1043".into());
        let references = opt("--references").unwrap_or_else(|| "all".into());
        for (i, part) in seeds.split(',').enumerate() {
            let seed: u64 = part.parse().expect("a seed");
            // The finding's scenes: three domes and one dome with a feature.
            let family = if i == 3 { "feat" } else { "dome" };
            let s = scene(family, seed);
            let refs: Vec<usize> = match references.as_str() {
                "all" => (0..s.passes.len()).collect(),
                "inside" => s.inside.iter().enumerate().filter(|(_, &x)| x).map(|(k, _)| k).collect(),
                _ => vec![0],
            };
            work.push((s, refs));
        }
    }
    if let Some(max_points) = opt("--thin").and_then(|v| v.parse::<usize>().ok()) {
        // The sample may be thinned, as the brief allows. Both sides get the same deterministic
        // voxel sample, so the comparison still isolates the graph rule.
        for (s, _) in &mut work {
            for pass in &mut s.passes {
                pass.points = scancraft_align::cloud::downsample_to(&pass.points, 1.5, max_points).0;
            }
        }
    }
    let pool = rayon::ThreadPoolBuilder::new().num_threads(jobs).build().expect("pool");
    let rows: Vec<Row> = pool.install(|| {
        work.par_iter()
            .flat_map(|(s, refs)| refs.par_iter().flat_map(|&r| run(s, r, &config, debug_edges)).collect::<Vec<_>>())
            .collect()
    });
    let mut tally: HashMap<(&str, &str), usize> = HashMap::new();
    for row in &rows {
        let class = row.class();
        let good = if row.good { "Good" } else { "not-Good" };
        *tally.entry((class, good)).or_insert(0) += 1;
        println!(
            "{:16} ref {} pass {} inside {} {:>10} {:>8.3} deg {:>8.3} mm {:>10} {:>6} {:>5.1}s {}",
            row.scene,
            row.reference,
            row.pass,
            row.inside as u8,
            class,
            row.rot,
            row.rms,
            good,
            row.pass,
            row.seconds,
            row.flags
        );
    }
    println!("--- tally (class, shown) ---");
    for key in ["right", "mid", "wrong", "not-placed"] {
        for good in ["Good", "not-Good"] {
            let n = tally.get(&(key, good)).copied().unwrap_or(0);
            if n > 0 || key != "mid" {
                println!("{key:>10} {good:>9}: {n}");
            }
        }
    }
    // Every right pass that is not shown Good, and every wrong pass shown Good: the cost and
    // the catch of the rule, by name.
    println!("--- right and not Good (cost) ---");
    for row in rows.iter().filter(|r| r.class() == "right" && !r.good) {
        println!("{} ref {} pass {}: {:.3} deg {:.3} mm [{}]", row.scene, row.reference, row.pass, row.rot, row.rms, row.flags);
    }
    println!("--- wrong and Good (missed) ---");
    for row in rows.iter().filter(|r| r.class() == "wrong" && r.good) {
        println!("{} ref {} pass {}: {:.3} deg {:.3} mm [{}]", row.scene, row.reference, row.pass, row.rot, row.rms, row.flags);
    }
}
