//! Development driver: prints the target metrics of the whole proof matrix for the seeds given
//! named by `SETUP_SEEDS`, one line per case, and a summary. Not run by `cargo test`.
//! The environment variable is mandatory so a final seed check cannot silently run the defaults.
//!
//! ```text
//! SETUP_SEEDS=1,2,3 cargo test --release -p scancraft-fusion --test setup_matrix -- --ignored --nocapture print_matrix
//! ```

mod support;

use glam::Vec3;
use support::*;

#[test]
#[ignore]
fn print_matrix() {
    let seeds: Vec<u64> = match std::env::var("SETUP_SEEDS") {
        Ok(value) => value
            .split(',')
            .map(|s| {
                s.trim()
                    .parse::<u64>()
                    .unwrap_or_else(|_| panic!("invalid SETUP_SEEDS value {s:?}"))
            })
            .collect(),
        Err(_) => panic!("SETUP_SEEDS must name the seeds to run, for example SETUP_SEEDS=1,2,3"),
    };
    assert!(!seeds.is_empty(), "SETUP_SEEDS named no seeds");
    eprintln!("setup matrix seeds: {seeds:?}");
    let mut all_fail = 0usize;
    let mut worst_part = 0.0f32;
    let mut worst_wall = 1.0f32;
    let mut worst_rec = 1.0f32;
    let mut worst_unrec = 1.0f32;
    let mut worst_rot = 0.0f32;
    let mut worst_disp = 0.0f32;
    let mut worst_surf_mean = 0.0f32;
    let mut worst_surf_p95 = 0.0f32;
    let mut worst_held_rot = 0.0f32;
    let mut worst_held_disp = 0.0f32;
    for seed in seeds {
        let start = std::time::Instant::now();
        let mut fails = 0usize;
        let cases = matrix_cases(seed);
        for spec in &cases {
            let (m, _r) = run_case(spec);
            let bad = check_targets(spec, &m);
            let status = if bad.is_empty() { "ok  ".to_string() } else { "FAIL".to_string() };
            if !bad.is_empty() {
                fails += 1;
            }
            println!(
                "{} {:?} n={} off={}/{} {:?} pts={} vis={:.2} far={} wall={} rec={} unrec={} | old rot={:.4} disp={:.4}/{:.4} | new surf={:.4}/{:.4} held_rot={:.4} held_disp={:.4} held={}/6 axis_std=[{:.4},{:.4},{:.4},{:.4},{:.4},{:.4}] noise={:.3} lim={:.2} rem={} crumb={} ref={:?}",
                status,
                spec.part,
                spec.noise,
                spec.off_mm,
                spec.off_deg,
                spec.vis,
                m.pass_points,
                m.visibility,
                percent(m.part_far_removed, m.part_far_total),
                percent(m.wall_low_kept, m.wall_low_total),
                percent(m.rec_removed, m.rec_total),
                percent(m.unrec_kept, m.unrec_total),
                m.rot_err_deg,
                m.disp_err_max,
                m.disp_err_mean,
                m.surf_mean,
                m.surf_p95,
                m.held_rot_deg,
                m.held_disp_max,
                m.held_count,
                m.axis_std[0],
                m.axis_std[1],
                m.axis_std[2],
                m.axis_std[3],
                m.axis_std[4],
                m.axis_std[5],
                m.noise_mm,
                m.limit_mm,
                m.removed,
                m.crumbs,
                m.refused
            );
            for b in &bad {
                println!("      {b}");
            }
            if m.refused.is_none() {
                if m.part_far_total > 0 {
                    worst_part = worst_part.max(m.part_far_share());
                }
                if m.wall_low_total > 0 {
                    worst_wall = worst_wall.min(m.wall_low_kept_share());
                }
                if m.rec_total > 0 {
                    worst_rec = worst_rec.min(m.rec_share());
                }
                if m.unrec_total > 0 {
                    worst_unrec = worst_unrec.min(m.unrec_kept_share());
                }
                worst_rot = worst_rot.max(m.rot_err_deg);
                worst_disp = worst_disp.max(m.disp_err_max);
                worst_surf_mean = worst_surf_mean.max(m.surf_mean);
                worst_surf_p95 = worst_surf_p95.max(m.surf_p95);
                worst_held_rot = worst_held_rot.max(m.held_rot_deg);
                worst_held_disp = worst_held_disp.max(m.held_disp_max);
            }
        }
        // Moved block and wrong setup.
        for (name, record, pass_base, moved) in [
            ("moved-block", setup_scene(), setup_scene(), Some((1usize, Vec3::new(5.0, 0.0, 0.0)))),
            // The wrong setup is recorded, but the pass scans the real scene.
            ("wrong-setup", wrong_setup_scene(), setup_scene(), None),
        ] {
            for part in [Part::Box, Part::Plate] {
                let spec = CaseSpec {
                    part,
                    noise: 0.05,
                    off_mm: 0.3,
                    off_deg: 0.0,
                    vis: Vis::Full,
                    seed,
                };
                let (m, r) = run_case_scenes(&spec, &record, &pass_base, moved);
                println!(
                    "{} {} {:?}: moved_total={} moved_kept={} ({:.1}%) moved_far_kept={:.1}% (of {}) rec={:.2}% far={:.4}% ref={:?} removed={}",
                    if (name == "moved-block" && m.moved_far_kept_share() >= 0.99 && m.rec_share() >= 0.98)
                        || (name == "wrong-setup" && r.refused.is_some() && m.removed == 0)
                    {
                        "ok  "
                    } else {
                        "FAIL"
                    },
                    name,
                    part,
                    m.moved_total,
                    m.moved_kept,
                    m.moved_kept_share() * 100.0,
                    m.moved_far_kept_share() * 100.0,
                    m.moved_far_total,
                    m.rec_share() * 100.0,
                    m.part_far_share() * 100.0,
                    r.refused,
                    m.removed
                );
                if name == "moved-block" && (m.moved_far_kept_share() < 0.99 || m.rec_share() < 0.98) {
                    fails += 1;
                }
                if name == "wrong-setup" && !(r.refused.is_some() && m.removed == 0) {
                    fails += 1;
                }
            }
        }
        println!(
            "seed {seed}: {} cases, {} failing, {:.1}s",
            cases.len(),
            fails,
            start.elapsed().as_secs_f32()
        );
        all_fail += fails;
    }
    println!(
        "worst over non-refused cases: part_far={:.4}% wall_low_kept={:.1}% rec={:.2}% unrec_kept={:.2}% | old rot_err={:.4} disp_err={:.4} | new surf_mean={:.4} surf_p95={:.4} held_rot={:.4} held_disp={:.4}",
        worst_part * 100.0,
        worst_wall * 100.0,
        worst_rec * 100.0,
        worst_unrec * 100.0,
        worst_rot,
        worst_disp,
        worst_surf_mean,
        worst_surf_p95,
        worst_held_rot,
        worst_held_disp
    );
    assert_eq!(all_fail, 0, "{all_fail} failing cases");
}
