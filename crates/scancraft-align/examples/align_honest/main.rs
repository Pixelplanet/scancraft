//! Seeded alignment sweep. Run with "work" or "held" and an optional range of case IDs.
//! "nine" runs the nine unseen cases that were wrong and Good, "ends" the twelve turned-over parts
//! with a missing end ([`missing_end`]). The environment variable `MOVED_TURNS` switches
//! [`RobustConfig::moved_turns`] on.
//! "through" prints the truth and every pair candidate with moved turns, plus the graph pose
//! for triples (set MOVED_TURNS for the graph). See the 2027-01-01 report for the columns.
//! "through-dense" repeats the nine and twelve with finer surface sampling in the renderer.
//! In the usual sweeps each line is one moving pass. Times exclude generation and diagnostic measurements.
//! Use "report BEFORE.json [AFTER.json]" for counts and changes, one file per split.
#[allow(dead_code)]
#[path = "../merge_ply.rs"]
mod merge_ply;
mod depth;
mod missing_end;
mod report;
mod scene;
mod through;

use scancraft_align::{
    align_robust, global::rival_ratio, outline::silhouette_match, pass_qualities, probe, Agreement, Candidate, GraphConfig, RobustAlignment, RobustConfig, Verdict,
};
use scancraft_core::Transform;
use scene::Scene;
use serde_json::{json, Value};
use std::time::Instant;

/// The default search, with the moved turns when `MOVED_TURNS` is set.
fn config() -> RobustConfig {
    RobustConfig { moved_turns: std::env::var_os("MOVED_TURNS").is_some() || RobustConfig::default().moved_turns, ..RobustConfig::default() }
}

/// The best score among the results within 2 degrees and 1 mm of the truth, over the best
/// result's; `None` when the right placement was not proposed.
fn right_ratio(r: &RobustAlignment, error: impl Fn(&Transform) -> Agreement) -> Option<f32> {
    let right = r.candidates.iter().chain(&r.alternatives).filter(|c| error(&c.alignment.transform).within(2., 1.));
    right.map(|c| c.score() / r.best.score().max(1e-6)).reduce(f32::max)
}

fn pair(s: &Scene) -> Value {
    let (src, tgt) = (&s.passes[1], &s.passes[0]);
    let start = Instant::now();
    let result = align_robust(src, tgt, &config());
    let seconds = start.elapsed().as_secs_f32();
    let Ok(r) = result else { return json!({"seconds":seconds}) };
    let points = probe(&src.points, 1000);
    let best = r.transform();
    let e = s.error(1, &best);
    let distinct = |c: &&Candidate| !Agreement::between(&best, &c.alignment.transform, &points).within(3., 5.);
    let mut rivals: Vec<_> = r
        .candidates
        .iter()
        .chain(&r.alternatives)
        .filter(distinct)
        .filter(|c| c.verdict() != Verdict::Poor)
        .collect();
    rivals.sort_by(|a, b| b.score().total_cmp(&a.score()));
    // Compare by the ambiguity check's ratio as well as the plain score.
    // Neither diagnostic excludes rivals vetoed later by the outline.
    let strongest = rivals
        .iter()
        .copied()
        .max_by(|a, b| rival_ratio(&r.best, a).total_cmp(&rival_ratio(&r.best, b)));
    let measure = |c: &Candidate| {
        let a = &c.alignment;
        let q = a.quality;
        let sil = silhouette_match(&src.points, &tgt.points, &a.transform);
        let error = s.error(1, &a.transform);
        json!({"deg":error.rotation_deg,"mm":error.offset_mm,"score":c.score(),
            "overlap":q.overlap,"reverse":c.reverse.overlap,"rmse":q.rmse_mm,"reverse_rmse":c.reverse.rmse_mm,"slide":q.slide_mm,
            "fine":c.fine.conflict,"back":c.reverse_fine.conflict,"noise":c.fine.noise_mm,
            "free":q.visibility_conflict,"coverage":sil.coverage,"outline":sil.contradicting_mm2,
            "verdict":c.verdict().label(),"detail":c.agrees_in_detail()})
    };
    // The app doubts a placement through a wall whose thickness is open.
    let wall_guess = r.best.through_wall.is_some_and(|w| !w.settled());
    json!({"seconds":seconds,"deg":e.rotation_deg,"mm":e.offset_mm,
        "good":r.verdict()==Verdict::Good && (r.agreement.is_none() || r.consistent) && !r.ambiguous() && !wall_guess,
        "ambiguous":r.ambiguous(),"confirmation":format!("{:?}",r.consistency),"votes":r.agreeing,
        "best":measure(&r.best),"next":rivals.first().map(|c| measure(c)),
        "ratio":strongest.map_or(0., |c| rival_ratio(&r.best,c)),
        "strongest":strongest.map(measure),
        "rival":r.ambiguity.map(|a| measure(&a.rival)),
        "right_rival":rivals.iter().any(|c| s.error(1,&c.alignment.transform).within(1.,1.5))})
}

fn triple(s: &Scene) -> Vec<Value> {
    triple_with(s, |_, _| {})
}

fn triple_with(s: &Scene, mut placed: impl FnMut(usize, Transform)) -> Vec<Value> {
    // Same Align All, joint refinement and weak-placement check as real_data_scraper.
    let scans: Vec<_> = s
        .passes
        .iter()
        .enumerate()
        .map(|(k, p)| merge_ply::Scan {
            name: k.to_string(),
            path: Default::default(),
            pass: p.clone(),
            file_points: 0,
            import_s: 0.,
            segment_s: 0.,
        })
        .collect();
    let graph = GraphConfig { robust: config(), ..Default::default() };
    let o = merge_ply::align_scans(&scans, &merge_ply::Options { graph, ..Default::default() });
    let g = &o.graph;
    let scored: Vec<_> = s.passes.iter().enumerate().map(|(k, p)| (k as u32, p, o.poses[k])).collect();
    let qualities = pass_qualities(&scored, 1.5);
    (1..3)
        .map(|k| {
            let Some(pose) = o.poses[k] else {
                return json!({"seconds":o.align_s/2.});
            };
            placed(k, pose);
            let q = qualities.iter().find(|(id, _)| *id == k as u32).unwrap().1;
            let e = s.error(k, &pose);
            let parent = g.parents[k].unwrap();
            let edge = g.edge(k, parent).unwrap();
            // As in the app, a guess about a wall counts for every pass that hangs on it.
            let mut chain = std::iter::successors(Some(k), |&c| g.parents[c]).take(3);
            let wall_guess = chain.any(|c| {
                let edge = g.parents[c].and_then(|p| g.edge(c, p));
                edge.and_then(|e| e.through_wall).is_some_and(|w| !w.settled())
            });
            let guess = wall_guess || g.is_ambiguous(k) || g.is_uncertain(k) || g.is_contested(k) || o.weak[k].is_some();
            json!({"seconds":o.align_s/2.,"deg":e.rotation_deg,"mm":e.offset_mm,
            "good":q.verdict()==Verdict::Good && !guess,"ambiguous":g.is_ambiguous(k),
            "parent":parent,"confirmation":format!("{:?}",edge.consistency),
            "cycle":g.cycles.first().map(|c|c.closed),"score":edge.score,"overlap":edge.quality.overlap})
        })
        .collect()
}

fn ends() {
    for id in 0..missing_end::COUNT {
        let s = missing_end::scene(id);
        let start = Instant::now();
        let result = align_robust(&s.passes[1], &s.passes[0], &config());
        let seconds = start.elapsed().as_secs_f32();
        let Ok(r) = result else {
            println!("{}", json!({"id":id,"part":s.name,"seconds":seconds}));
            continue;
        };
        let e = s.error(&r.transform());
        let right = right_ratio(&r, |t| s.error(t));
        let good = r.verdict() == Verdict::Good && (r.agreement.is_none() || r.consistent) && !r.ambiguous();
        println!("{}", json!({"id":id,"part":s.name,"symmetric":s.nearly_symmetric,"missing":s.missing,"cut_pass":s.cut_pass,"deg":e.rotation_deg,"mm":e.offset_mm,
            "good":good,"ambiguous":r.ambiguous(),"verdict":r.verdict().label(),"right_ratio":right,"seconds":seconds,
            "pose":format!("{:?}{:?}", r.transform().rotation.to_array().map(f32::to_bits), r.transform().translation.to_array().map(f32::to_bits))}));
    }
}

/// The moving passes of the sweep's unseen cases (240 to 479 of both series) that were wrong and
/// Good on 6de4ef1c: (held, case, moving pass).
const NINE: [(bool, usize, usize); 9] = [(false, 261, 1), (false, 341, 1), (false, 362, 1), (false, 381, 1), (false, 461, 1), (false, 470, 2), (true, 332, 1), (true, 360, 1), (true, 393, 1)];

fn nine() {
    for (held, id, k) in NINE {
        let s = Scene::new(id, held);
        let row = if s.passes.len() == 2 { pair(&s) } else { triple(&s).swap_remove(k - 1) };
        let proposed = align_robust(&s.passes[k], &s.passes[0], &config()).ok().and_then(|r| right_ratio(&r, |t| s.error(k, t)));
        println!("{}", json!({"split":if held { "held" } else { "work" },"id":id,"k":k,"part":s.part,"scans":s.passes.len(),"crop":s.crop,"right_ratio":proposed,
            "deg":row["deg"],"mm":row["mm"],"good":row["good"],"ambiguous":row["ambiguous"],"right_rival":row["right_rival"],"seconds":row["seconds"]}));
    }
}

fn main() {
    let mut args = std::env::args().skip(1);
    let held = match args.next().as_deref() {
        Some("report") => return report::compare(&args.next().expect("report BEFORE [AFTER]"), args.next()),
        Some("ends") => return ends(),
        Some("nine") => return nine(),
        Some("through") => return through::run(false),
        Some("through-dense") => return through::run(true),
        Some("work") => false,
        Some("held") => true,
        _ => panic!("work|held [start [end]], nine, ends, through, through-dense, report"),
    };
    let start = args.next().map(|a| a.parse().unwrap()).unwrap_or(0);
    let end = args.next().map(|a| a.parse().unwrap()).unwrap_or(240);
    for id in start..end {
        let s = Scene::new(id, held);
        let rows = if s.passes.len() == 2 { vec![pair(&s)] } else { triple(&s) };
        for (i, result) in rows.into_iter().enumerate() {
            println!(
                "{}",
                json!({"id":id,"k":i+1,"part":s.part,"scans":s.passes.len(),"noise":s.noise,
                "table":s.table,"views":s.views,"crop":s.crop,"result":result})
            );
        }
    }
}
