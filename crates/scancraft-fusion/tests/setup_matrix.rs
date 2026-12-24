//! Development driver: prints the target metrics of the whole proof matrix for the seeds given
//! as arguments (default 1 2 3), one line per case, and a summary. Not run by `cargo test`.
//!
//! The known Low-visibility correction misses documented in the report are counted separately
//! from classification and safety failures. The driver exits unsuccessfully for the latter, so
//! a regression cannot hide behind the known correction limitation. No target is changed.
//!
//! ```text
//! cargo test --release -p scancraft-fusion --test setup_matrix -- --ignored --nocapture [seeds]
//! ```

mod support;

use glam::Vec3;
use support::*;

#[test]
fn known_miss_classification_does_not_hide_other_target_failures() {
    let spec = CaseSpec {
        part: Part::Box,
        noise: 0.15,
        off_mm: 0.3,
        off_deg: 0.0,
        vis: Vis::Low,
        seed: 1,
    };
    let mut m = Metrics {
        part_far_total: 100,
        part_far_removed: 0,
        wall_low_total: 100,
        wall_low_kept: 100,
        rec_total: 100,
        rec_removed: 100,
        unrec_total: 100,
        unrec_kept: 100,
        surf_mean: 0.01,
        surf_p95: 0.02,
        held_rot_deg: 0.04,
        held_disp_max: 0.06,
        ..Metrics::default()
    };
    assert!(!check_targets(&spec, &m).is_empty());
    assert!(is_known_low_visibility_correction_miss(&spec, &m));

    m.rec_total = 100;
    m.rec_removed = 97;
    assert!(!is_known_low_visibility_correction_miss(&spec, &m));

    m.rec_removed = 100;
    m.part_far_total = 100;
    m.part_far_removed = 1;
    assert!(!is_known_low_visibility_correction_miss(&spec, &m));

    m.part_far_removed = 0;
    m.surf_mean = 0.06;
    assert!(!is_known_low_visibility_correction_miss(&spec, &m));

    m.surf_mean = 0.01;
    m.held_rot_deg = 0.02;
    m.held_disp_max = 0.04;
    assert!(!is_known_low_visibility_correction_miss(&spec, &m));
}

#[test]
#[ignore]
fn print_matrix() {
    let args: Vec<String> = std::env::args().collect();
    // Seeds are the arguments after a `--` (cargo test passes its own flags before them).
    let seeds: Vec<u64> = match args.iter().position(|a| a == "--") {
        Some(i) => args[i + 1..].iter().filter_map(|a| a.parse().ok()).collect(),
        None => Vec::new(),
    };
    let seeds: Vec<u64> = if seeds.is_empty() { vec![1, 2, 3] } else { seeds };
    let mut all_fail = 0usize;
    let mut known_correction_misses = 0usize;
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
                if is_known_low_visibility_correction_miss(&spec, &m) {
                    known_correction_misses += 1;
                }
            }
            println!(
                "{} {:?} n={} off={}/{} {:?} pts={} vis={:.2} far={:.4}% wall={:.1}% rec={:.2}% unrec={:.2}% | old rot={:.4} disp={:.4}/{:.4} | new surf={:.4}/{:.4} held_rot={:.4} held_disp={:.4} held={}/6 axis_std=[{:.4},{:.4},{:.4},{:.4},{:.4},{:.4}] noise={:.3} lim={:.2} rem={} crumb={} ref={:?}",
                status,
                spec.part,
                spec.noise,
                spec.off_mm,
                spec.off_deg,
                spec.vis,
                m.pass_points,
                m.visibility,
                m.part_far_share() * 100.0,
                m.wall_low_kept_share() * 100.0,
                m.rec_share() * 100.0,
                m.unrec_kept_share() * 100.0,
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
                worst_part = worst_part.max(m.part_far_share());
                worst_wall = worst_wall.min(m.wall_low_kept_share());
                worst_rec = worst_rec.min(m.rec_share());
                worst_unrec = worst_unrec.min(m.unrec_kept_share());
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
    let unexpected_failures = all_fail - known_correction_misses;
    println!(
        "target failures: {all_fail} total, {known_correction_misses} known Low-visibility correction misses, {unexpected_failures} unexpected"
    );
    assert_eq!(
        unexpected_failures, 0,
        "{unexpected_failures} classification, safety, or new correction failures (known Low-visibility correction misses: {known_correction_misses})"
    );
}
