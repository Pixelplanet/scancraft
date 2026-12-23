//! Turntable passes with stickers of a part whose wide round foot looks like a turntable.

#[path = "support/round_foot_sim.rs"]
mod sim;

use sim::{print, run, Mode, Outcome, Scene};

/// Runs the passes, several at once, and prints them.
fn run_all(name: &str, jobs: &[(Scene, Mode)], threads: usize) -> Vec<Outcome> {
    let next = std::sync::atomic::AtomicUsize::new(0);
    let rows = std::sync::Mutex::new(vec![None; jobs.len()]);
    std::thread::scope(|s| for _ in 0..threads {
        s.spawn(|| loop {
            let k = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            let Some((scene, mode)) = jobs.get(k) else { break };
            let o = run(scene, *mode);
            print(name, scene, *mode, &o);
            rows.lock().unwrap()[k] = Some(o);
        });
    });
    rows.into_inner().unwrap().into_iter().flatten().collect()
}

/// No frame at a wrong pose, few lost ones, and the whole foot in the cloud. A part with few stickers
/// in view waits at the start until enough of the turntable's have come into view.
fn check(name: &str, jobs: &[(Scene, Mode)]) {
    for ((scene, mode), o) in jobs.iter().zip(run_all(name, jobs, 2)) {
        let what = format!("{name}, {mode:?}, {scene:?}: {o:?}");
        assert_eq!(o.bad, 0, "{what}");
        assert!(o.lost * 10 <= scene.frames && o.tracked >= scene.frames * 2 / 5, "{what}");
        assert!(o.foot >= 0.95, "{what}");
        assert_eq!(o.map.1, 0, "no still sticker in the object's map: {what}");
        if scene.stickers.1 > 0 && scene.stickers.2 == 0 {
            assert!(o.plane.1 < o.plane.0 - 4.0, "the plane goes down to the turntable: {what}");
        }
    }
}

/// Review of 2026-12-23: the plane sits on the wide foot of the part, stickers on the foot confirm it,
/// and those on the turntable around it were taken for the still table's for the whole pass. Frames
/// were fused up to 48 degrees off with the state "Tracking".
#[test]
fn stickers_on_the_turntable_around_a_wide_foot_turn_with_it() {
    check("around a foot", &[
        (Scene::new((140.0, 12.0), (5, 14, 0), true, 2), Mode::StoredMap),
        (Scene::new((140.0, 12.0), (5, 14, 0), true, 2), Mode::Marker),
        (Scene::new((140.0, 12.0), (5, 14, 0), false, 6), Mode::MapOnTheWay),
        (Scene::new((131.0, 10.0), (3, 16, 0), false, 53), Mode::Marker),
    ]);
}

/// Review of 2026-12-23: from 95 mm of radius on a foot was taken for a turntable for sure and cut
/// off, with or without stickers on the turntable.
#[test]
fn a_foot_as_wide_as_a_turntable_is_kept() {
    let scene = |radius, stickers| Scene { body: (48.0, 110.0), ..Scene::new((radius, 12.0), stickers, false, 1) };
    check("wide as a turntable", &[(scene(98.0, (8, 0, 0)), Mode::Marker), (scene(105.0, (5, 14, 0)), Mode::Marker)]);
}

/// The other way round: a real turntable's disc on a still table, stickers on both. The scanner is held
/// in the hand, and the turntable starts late: until then the table's stickers seem to turn as well.
#[test]
fn stickers_on_the_still_table_stay_out_whenever_the_turntable_starts() {
    let scene = |starts_at, held| Scene { platter: (80.0, 8.0), starts_at, frames: starts_at + 50, ..Scene::new((45.0, 12.0), (0, 12, 13), held, 1) };
    check("still table", &[(scene(45, true), Mode::Marker), (scene(0, false), Mode::StoredMap), (scene(0, true), Mode::MapOnTheWay)]);
}

/// `FOOT_SET=wide|sure|disc|late|random FOOT_SEEDS=1-3 cargo test --release -p scancraft-pipeline
/// --test turntable_round_foot -- --ignored --nocapture sweep`
#[test]
#[ignore = "measurement"]
fn sweep() {
    let set = std::env::var("FOOT_SET").unwrap_or_else(|_| "wide".into());
    let seeds = std::env::var("FOOT_SEEDS").unwrap_or_else(|_| "1-3".into());
    let (from, to) = seeds.split_once('-').expect("FOOT_SEEDS=from-to");
    let seeds = from.parse::<u64>().unwrap()..=to.parse::<u64>().unwrap();
    let mut jobs: Vec<(Scene, Mode)> = Vec::new();
    let modes = [Mode::Marker, Mode::MapOnTheWay, Mode::StoredMap];
    for seed in seeds {
        // A number in 0..1 that depends on the seed and `salt` only.
        let pick = |salt: u64| (seed.wrapping_mul(0x9E37_79B9_7F4A_7C15).wrapping_add(salt.wrapping_mul(0xD1B5_4A32_D192_ED03)) >> 20) % 10_000;
        let between = |salt: u64, low: f32, high: f32| low + (high - low) * pick(salt) as f32 / 10_000.0;
        match set.as_str() {
            "wide" => for mode in modes { for held in [false, true] { jobs.push((Scene::new((140.0, 12.0), (5, 14, 0), held, seed), mode)); } },
            // A tall wide body leaves the foot's ring as the only flat face the depth shows much of.
            "sure" => for held in [false, true] { for stickers in [(5, 14, 0), (0, 14, 0), (8, 0, 0)] { for r in [98.0, 100.0, 105.0, 110.0] { for body in [(38.0, 90.0), (48.0, 110.0)] {
                jobs.push((Scene { body, ..Scene::new((r, 12.0), stickers, held, seed) }, Mode::Marker));
            } } } },
            "random" => jobs.push((Scene {
                body: (between(1, 18.0, 35.0), between(2, 35.0, 80.0)),
                ..Scene::new((between(3, 80.0, 140.0), between(4, 6.0, 25.0)), (3 + pick(5) as usize % 6, 6 + pick(6) as usize % 15, 0), pick(7) % 2 == 0, seed)
            }, modes[pick(8) as usize % 3])),
            // A real disc on a still table, with stickers on both: the foot is a part on the disc.
            "disc" => for mode in modes { for held in [false, true] { for r in [80.0, 105.0] { for table in [0, 13] {
                jobs.push((Scene { platter: (r, 8.0), ..Scene::new((45.0, 12.0), (0, 12, table), held, seed) }, mode));
            } } } },
            // The same, but the turntable starts late, under a scanner that is held in the hand.
            "late" => for mode in modes { for r in [80.0, 105.0] { for starts_at in [20, 45] {
                jobs.push((Scene { platter: (r, 8.0), starts_at, frames: starts_at + 80, ..Scene::new((45.0, 12.0), (0, 12, 13), true, seed) }, mode));
            } } },
            other => panic!("FOOT_SET={other}"),
        }
    }
    let number = |name: &str| std::env::var(name).ok().map(|v| v.parse::<f32>().expect("a number"));
    for (scene, _) in &mut jobs {
        scene.step_deg = number("FOOT_STEP").unwrap_or(scene.step_deg);
        scene.frames = number("FOOT_FRAMES").map_or(scene.frames, |n| n as usize);
    }
    let rows = run_all(&set, &jobs, std::env::var("FOOT_THREADS").map_or(2, |v| v.parse().unwrap()));
    println!("SUM {set}: {} passes, tracked {}, lost {}, bad {}, passes with 5 or more bad {}, foot kept under 90 % in {}, mean {:.1} %",
        rows.len(), rows.iter().map(|o| o.tracked).sum::<usize>(), rows.iter().map(|o| o.lost).sum::<usize>(), rows.iter().map(|o| o.bad).sum::<usize>(),
        rows.iter().filter(|o| o.bad >= 5).count(), rows.iter().filter(|o| o.foot < 0.9).count(), 100.0 * rows.iter().map(|o| o.foot).sum::<f32>() / rows.len() as f32);
}
