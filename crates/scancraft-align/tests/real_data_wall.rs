//! What the thin-wall path (`scancraft_align::thin_wall`) does on the real Revo shell scans, where
//! S1 (outside) and S2 (inside) touch only along a barely scanned rim: the report of
//! `docs/reports/2026-12-15-thin-wall-align.md`. Prints, for S2 -> S1 and S3 -> S1, the result with
//! and without the path and how far each is from the verified transform.
//!
//! ```text
//! SCANCRAFT_ALIGN_DATA=<list> cargo test --release -p scancraft-align --test real_data_wall -- --ignored --nocapture
//! ```

#[allow(dead_code)]
#[path = "../examples/merge_ply.rs"]
mod merge_ply;

use std::path::PathBuf;

use glam::{Quat, Vec3};
use merge_ply::{load_scan, matrix_from_rows};
use scancraft_align::{align_robust, probe, rigid, Agreement, RobustConfig};
use scancraft_core::Transform;

const S2_TO_S1: &str = "0.635382 0.742112 -0.213446 57.429396  0.549496 -0.628726 -0.550234 178.606454  -0.542534 0.232321 -0.807269 860.223872  0 0 0 1";
const S3_TO_S1: ([f32; 4], [f32; 3]) = ([0.4901299, -0.5595679, 0.263982, 0.6139789], [160.2772, 418.6023, 296.6215]);

fn files() -> Option<std::collections::HashMap<String, PathBuf>> {
    let root = PathBuf::from(std::env::var_os("SCANCRAFT_ALIGN_DATA")?);
    let text = std::fs::read_to_string(&root).ok()?;
    let base = root.parent()?.to_path_buf();
    Some(text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')).filter_map(|l| l.split_once('=')).map(|(k, v)| (k.trim().to_string(), base.join(v.trim()))).collect())
}

#[test]
#[ignore = "needs the Revo scans (SCANCRAFT_ALIGN_DATA)"]
fn the_thin_wall_path_on_the_real_shell_scans() {
    let Some(files) = files() else {
        eprintln!("SCANCRAFT_ALIGN_DATA is not set; skipping");
        return;
    };
    let scan = |key: &str, name: &str| load_scan(&files[key], name, false).expect("load scan");
    let (s1, s2, s3) = (scan("S1", "S1"), scan("S2", "S2"), scan("S3", "S3"));
    let truth_s2 = matrix_from_rows(S2_TO_S1).expect("truth");
    let (q, t) = S3_TO_S1;
    let truth_s3 = rigid(Quat::from_array(q), Vec3::from(t));
    for (name, source, truth) in [("S2 -> S1", &s2, truth_s2), ("S3 -> S1", &s3, truth_s3)] {
        for with in [false, true] {
            let config = if with { RobustConfig::default() } else { RobustConfig { thin_wall: None, ..RobustConfig::default() } };
            let start = std::time::Instant::now();
            let r = align_robust(&source.pass, &s1.pass, &config);
            match r {
                Ok(r) => {
                    let found: Transform = r.transform();
                    let off = Agreement::between(&found, &truth, &probe(&source.pass.points, 3000));
                    eprintln!(
                        "{name} thin wall {}: {:?}, consistent {}, ambiguous {}, score {:.3}, through the wall {:?}; from the verified transform {:.2} deg / {:.2} mm; {:.0} s",
                        if with { "on " } else { "off" },
                        r.verdict(),
                        r.consistent,
                        r.ambiguous(),
                        r.best.score(),
                        r.best.through_wall,
                        off.rotation_deg,
                        off.offset_mm,
                        start.elapsed().as_secs_f32()
                    );
                    for c in r.candidates.iter().take(12) {
                        let off = Agreement::between(&c.alignment.transform, &truth, &probe(&source.pass.points, 3000));
                        eprintln!("    candidate: score {:.3}, {:?}, through the wall {:?}, {:.2} deg / {:.2} mm from the verified transform", c.score(), c.alignment.quality.verdict(), c.through_wall.map(|w| (w.thickness_mm, w.supporting)), off.rotation_deg, off.offset_mm);
                    }
                }
                Err(e) => eprintln!("{name} thin wall {}: no placement ({e})", if with { "on " } else { "off" }),
            }
        }
    }
}
