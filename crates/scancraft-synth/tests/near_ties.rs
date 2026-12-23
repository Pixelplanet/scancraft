//! The near ties of `examples/synth_near_ties.rs` as a test: every case reaches its expected
//! outcome. The scenes are generated into a temporary folder, so it needs no data set; ignored
//! because that takes minutes.
//!
//! ```text
//! cargo test --release -p scancraft-synth --test near_ties -- --ignored --nocapture
//! ```

#[allow(dead_code)]
#[path = "../examples/synth_near_ties.rs"]
mod synth_near_ties;

#[test]
#[ignore = "generates and aligns four full-size scenes"]
fn near_ties_reach_their_expected_outcomes() {
    let root = std::env::temp_dir().join(format!("scancraft-near-ties-{}", std::process::id()));
    let missed = synth_near_ties::run(&root, false);
    let _ = std::fs::remove_dir_all(&root);
    assert!(missed.is_empty(), "{missed:#?}");
}
