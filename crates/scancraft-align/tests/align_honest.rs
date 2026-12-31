//! Regressions from the working split of the alignment sweep.
#[allow(dead_code)]
#[path = "../examples/align_honest/scene.rs"]
mod scene;

use scancraft_align::{align_robust, RobustConfig};
use scene::Scene;

#[test]
fn matching_the_cuts_on_a_tray_does_not_settle_a_half_turn() {
    // The cuts at opposite ends coincide after a half turn. The feature runs
    // agree there. At the smaller true overlap the raised mark lines up.
    let s = Scene::new(60, false);
    let r = align_robust(&s.passes[1], &s.passes[0], &RobustConfig::default()).unwrap();
    let right = |t: &scancraft_core::Transform| s.error(1, t).within(1., 1.5);
    assert!(!right(&r.transform()), "premise: the half turn wins on overlap");
    let doubt = r.ambiguity.expect("the half turn must ask");
    assert!(doubt.ratio < RobustConfig::default().ambiguity_ratio, "premise: only the tie on the shared surface asks: {}", doubt.ratio);
    assert!(right(&doubt.rival.alignment.transform));
    assert!(r.alternatives.iter().any(|c| right(&c.alignment.transform)));
}

#[test]
fn both_turns_of_a_plain_tray_fit() {
    let s = Scene::new(48, false);
    let r = align_robust(&s.passes[1], &s.passes[0], &RobustConfig::default()).unwrap();
    let other = r.ambiguity.expect("equivalent half turn");
    assert!(other.agreement.rotation_deg > 175.);
    assert!(r.consistent);
    for c in [r.best, other.rival] {
        assert_eq!(c.verdict(), scancraft_align::Verdict::Good);
        assert!(s.error(1, &c.alignment.transform).within(1., 1.5));
    }
}

#[test]
fn a_partial_fit_against_the_outline_does_not_unsettle_a_box() {
    let s = Scene::new(102, false);
    let r = align_robust(&s.passes[1], &s.passes[0], &RobustConfig::default()).unwrap();
    assert!(s.error(1, &r.transform()).within(1., 1.5));
    assert_eq!(r.verdict(), scancraft_align::Verdict::Good);
    assert!(!r.ambiguous());
}

/// The sweep's unseen cases 362 (each pass misses one end of a box) and 332 (one pass misses
/// one end): the right placement is a half turn moved along the box, which only
/// [`RobustConfig::moved_turns`] proposes. The default result is wrong and Good.
#[test]
fn moved_turns_propose_the_placement_of_a_box_with_an_end_missing() {
    let right = |s: &Scene, c: &scancraft_align::Candidate| s.error(1, &c.alignment.transform).within(2., 1.);
    for (id, held) in [(362, false), (332, true)] {
        let s = Scene::new(id, held);
        let plain = align_robust(&s.passes[1], &s.passes[0], &RobustConfig::default()).unwrap();
        assert!(!plain.candidates.iter().chain(&plain.alternatives).any(|c| right(&s, c)), "{id}: premise");
        let config = RobustConfig { moved_turns: true, ..RobustConfig::default() };
        let r = align_robust(&s.passes[1], &s.passes[0], &config).unwrap();
        assert!(r.alternatives.iter().any(|c| right(&s, c)), "{id}: not proposed");
        assert!(r.ambiguous(), "{id}: the wrong best result must ask");
    }
}
