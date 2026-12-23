//! Two of the Revo shell scans (`revo-shell-v1`) with their tables and marker blocks left in: S1
//! shows the outside of the part and S3 the inside, and Align finds the placement through the wall.
//!
//! `real_data.rs` allows whole scenes to stay unconnected, so it does not notice when this one is
//! lost. It was, for a while: the estimated visibility conflict of scans without views judged the
//! two faces of the wall against each other.
//!
//! ```text
//! SCANCRAFT_ALIGN_DATA=<list> cargo test --release -p scancraft-align --test real_data_whole_scene -- --ignored --nocapture
//! ```

#[allow(dead_code)]
#[path = "../examples/merge_ply.rs"]
mod merge_ply;

use std::path::Path;

use glam::{Quat, Vec3};
use scancraft_align::{align_robust, probe, rigid, Agreement, PassCloud, RobustConfig, Verdict};

/// The verified S3 -> S1 transform of `real_data.rs`, and its limits against it.
const S3_TO_S1: ([f32; 4], [f32; 3]) = ([0.4901299, -0.5595679, 0.263982, 0.6139789], [160.2772, 418.6023, 296.6215]);
const MAX_ROTATION_DEG: f32 = 1.5;
const MAX_OFFSET_MM: f32 = 3.0;

fn whole_scene(list: &Path, key: &str) -> PassCloud {
    let text = std::fs::read_to_string(list).unwrap_or_else(|e| panic!("{}: {e}", list.display()));
    let line = text.lines().filter_map(|l| l.split_once('=')).find(|(k, _)| k.trim() == key);
    let (_, path) = line.unwrap_or_else(|| panic!("no {key} in the list"));
    let path = list.parent().unwrap_or(Path::new(".")).join(path.trim());
    merge_ply::load_scan(&path, key, true).unwrap_or_else(|e| panic!("{key}: {e}")).pass
}

#[test]
#[ignore = "needs the Revo scans (SCANCRAFT_ALIGN_DATA), several minutes"]
fn the_two_faces_of_the_shell_are_placed_with_their_tables_left_in() {
    let Some(list) = std::env::var_os("SCANCRAFT_ALIGN_DATA") else {
        eprintln!("SCANCRAFT_ALIGN_DATA is not set: skipped");
        return;
    };
    let (s1, s3) = (whole_scene(Path::new(&list), "S1"), whole_scene(Path::new(&list), "S3"));
    let found = align_robust(&s1, &s3, &RobustConfig::default()).expect("aligned");
    let (q, t) = S3_TO_S1;
    let truth = rigid(Quat::from_array(q), Vec3::from(t)).inverse();
    let error = Agreement::between(&found.transform(), &truth, &probe(&s1.points, 4000));
    eprintln!("S1 -> S3, whole scenes: {:.2} deg / {:.2} mm, {}, {:?}, through a wall {}", error.rotation_deg, error.offset_mm, found.verdict().label(), found.consistency, found.best.through_wall.is_some());
    assert!(error.within(MAX_ROTATION_DEG, MAX_OFFSET_MM), "{error:?}");
    assert!(found.verdict() == Verdict::Good && found.consistent && !found.ambiguous());
}
