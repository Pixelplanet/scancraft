//! Measure the proposed veto before changing the judge. Emit one JSON line per pose.
//! The symmetry search can retain several very similar poses. Keep them all.
use super::{
    depth::{render, Frame},
    missing_end,
    scene::Scene,
    NINE,
};
use scancraft_align::{align_robust, compose, Agreement, Candidate, PassCloud, RobustConfig};
use scancraft_core::Transform;
use serde_json::{json, Value};

const MARGINS: [f32; 4] = [0., 0.5, 1., 2.5];

/// Fraction of the other pass's points seen through by at least one or two
/// different cameras. Missing rays give no vote. Each point counts at most once.
fn share(src: &PassCloud, frames: &[Frame], pose: &Transform, drift: bool, table: bool) -> Value {
    let views: Vec<_> = frames
        .iter()
        .map(|f| {
            let local = if drift { &f.drifted } else { &f.sensor_from_pass };
            (compose(local, pose), if table { &f.view } else { &f.part_only })
        })
        .collect();
    let mut once = [0; MARGINS.len()];
    let mut twice = once;
    for &(p, _) in &src.points {
        let mut votes = [0; MARGINS.len()];
        for (sensor, view) in &views {
            let q = sensor.transform_point3(p);
            for (count, margin) in votes.iter_mut().zip(MARGINS) {
                if !view.sees_through(q, margin) {
                    break;
                }
                *count += 1;
            }
        }
        for (i, n) in votes.into_iter().enumerate() {
            once[i] += usize::from(n >= 1);
            twice[i] += usize::from(n >= 2);
        }
    }
    let fraction = |n: usize| n as f64 / src.points.len() as f64;
    json!({"points":src.points.len(), "once":once.map(fraction), "twice":twice.map(fraction)})
}

struct Pair<'a> {
    case: &'a str,
    part: &'a str,
    passes: &'a [PassCloud],
    frames: &'a [Vec<Frame>],
    k: usize,
}

impl Pair<'_> {
    fn measure(&self, truth: Transform, error: impl Fn(&Transform) -> Agreement, graph: Option<Transform>) {
        let k = self.k;
        let (src, tgt) = (&self.passes[k], &self.passes[0]);
        let print = |kind: &str, pose: Transform, c: Option<&Candidate>| {
            let both = |drift, table| {
                [
                    share(src, &self.frames[0], &pose, drift, table),
                    share(tgt, &self.frames[k], &pose.inverse(), drift, table),
                ]
            };
            let e = error(&pose);
            println!(
                "{}",
                json!({
                    "case":self.case, "part":self.part, "k":k, "kind":kind,
                    "deg":e.rotation_deg, "mm":e.offset_mm, "right":e.within(2., 1.),
                    "score":c.map(Candidate::score), "verdict":c.map(|c| c.verdict().label()),
                    "source":c.map(|c|format!("{:?}", c.symmetry)),
                    "margins_mm":MARGINS, "table":both(false,true),
                    "part_only":both(false,false),
                    "drift":(kind=="truth").then(||both(true,true)),
                })
            );
        };
        print("truth", truth, None);
        if let Some(t) = graph {
            print("graph", t, None);
        }
        let cfg = RobustConfig {
            moved_turns: true,
            ..Default::default()
        };
        if let Ok(r) = align_robust(src, tgt, &cfg) {
            print("best", r.transform(), Some(&r.best));
            for c in r.candidates.iter().chain(&r.alternatives) {
                print("candidate", c.alignment.transform, Some(c));
            }
        }
    }
}

fn sweep(held: bool, id: usize, only: Option<usize>, dense: bool) {
    let mut frames = vec![];
    let s = Scene::record(id, held, dense, |c| frames.push(render(c, dense)));
    let case = format!("{}-{id}", if held { "held" } else { "work" });
    let mut placed = vec![None; s.passes.len()];
    if s.passes.len() == 3 {
        super::triple_with(&s, |k, t| placed[k] = Some(t));
    }
    for (k, &t) in placed.iter().enumerate().skip(1) {
        if only.is_none_or(|i| k == i) {
            Pair {
                case: &case,
                part: s.part,
                passes: &s.passes,
                frames: &frames,
                k,
            }
            .measure(s.truth[k], |p| s.error(k, p), t);
        }
    }
}

pub fn run(dense: bool) {
    for (held, id, k) in NINE {
        sweep(held, id, Some(k), dense);
    }
    for id in 0..missing_end::COUNT {
        let mut frames = vec![];
        let s = missing_end::record(id, dense, |c| frames.push(render(c, dense)));
        Pair {
            case: &format!("end-{id}"),
            part: s.name,
            passes: &s.passes,
            frames: &frames,
            k: 1,
        }
        .measure(s.truth, |p| s.error(p), None);
    }
    if !dense {
        for id in 0..60 {
            sweep(false, id, None, false);
        }
    }
}
