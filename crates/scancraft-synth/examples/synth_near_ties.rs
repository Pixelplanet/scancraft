//! The near ties among the synthetic scenes: passes that can be placed in two ways that fit almost
//! equally well (half way round, or turned over onto the wrong face), each with the outcome Align
//! has to reach. The passes are cleaned with the app's Plane Cut and Isolate Object, as in
//! `tests/align_two_face.rs` (`synth_align` uses the isolation of Import Scan, so its numbers
//! differ). Hand-built parts are in `crates/scancraft-align/tests/near_ties.rs`, the real ice
//! scraper in `real_data_scraper.rs` beside it; the words mean the same in all three:
//!
//! - **right**: within 1 degree and 1.5 mm RMS of the truth;
//! - **settled**: Good, the direction check passed, not ambiguous (what the app shows as Good);
//! - **asks**: not settled, and a wrong best placement is flagged ambiguous or Poor;
//! - **offered**: one of the placements the app lets the user step through is right.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_near_ties -- <data dir> [--check] [--candidates]
//! ```
//!
//! A scene missing in the data dir is generated there. `--check` exits with 1 when an outcome is
//! not the expected one.

use std::path::Path;
use std::time::Instant;

use glam::Vec3;
use scancraft_align::{probe, Agreement, Candidate, Oriented, RobustAlignment, Verdict};
use scancraft_core::Transform;
use scancraft_synth::{app_pipeline as app, scenes, write, Truth};

/// What a case has to reach. A wrong placement that is settled fails every one of them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Expect {
    /// Right and not flagged.
    Clear,
    /// Right; asking anyway is allowed.
    Right,
    /// Right, or the user is asked.
    RightOrAsks,
}

/// (scene, pass moved onto pass 1, expected).
pub const CASES: [(&str, usize, Expect); 4] = [
    ("box_edges", 2, Expect::RightOrAsks),
    ("shell_three_pass", 2, Expect::RightOrAsks),
    ("flat_vents", 2, Expect::Right),
    ("flat_vents_same_side", 2, Expect::Clear),
];

#[derive(Debug, Clone, Copy)]
pub struct Outcome {
    pub error: Agreement,
    pub verdict: Verdict,
    pub settled: bool,
    pub ambiguity: Option<f32>,
    pub offered: bool,
    pub seconds: f32,
}

impl Outcome {
    pub fn right(&self) -> bool {
        near(&self.error)
    }

    pub fn meets(&self, expect: Expect) -> bool {
        let asks = !self.settled && (self.ambiguity.is_some() || self.verdict == Verdict::Poor);
        match expect {
            Expect::Clear => self.right() && self.ambiguity.is_none(),
            Expect::Right => self.right(),
            Expect::RightOrAsks => self.right() || asks,
        }
    }
}

fn near(e: &Agreement) -> bool {
    e.within(1.0, 1.5)
}

/// The placements the app offers (`apps/scancraft/src/alignment.rs::placements`).
fn offers(r: &RobustAlignment, source: &[Oriented]) -> Vec<Transform> {
    let probe = probe(source, 1000);
    let mut others: Vec<&Candidate> = r.candidates.iter().chain(&r.alternatives).filter(|c| c.verdict() != Verdict::Poor).collect();
    others.sort_by(|a, b| b.score().total_cmp(&a.score()));
    let mut kept = vec![r.transform()];
    for c in others {
        if kept.len() < 8 && kept.iter().all(|k| !Agreement::between(k, &c.alignment.transform, &probe).within(1.5, 2.0)) {
            kept.push(c.alignment.transform);
        }
    }
    kept
}

/// Aligns pass `pass` (from 1) of scene `name` onto its pass 1.
pub fn place(root: &Path, name: &str, pass: usize, candidates: bool) -> Result<Outcome, String> {
    let dir = root.join(name);
    if !dir.join(write::TRUTH_FILE).is_file() {
        let scene = scenes::build(name, &scenes::Options::default()).ok_or(format!("no scene {name}"))?;
        write::generate(&scene, root, &write::Options { reference_mesh: false, ..Default::default() }).map_err(|e| format!("generate {name}: {e}"))?;
    }
    let truth = Truth::load(&dir).map_err(|e| format!("{name}: {e}"))?;
    let passes = app::load_passes(&dir, &truth)?;
    let isolations: Vec<app::Isolation> = passes.iter().map(|p| app::isolate_after_cut(&p.points, &app::plane_cut(&p.points, 0.5)).0).collect();
    let poses: Vec<Transform> = passes.iter().map(|p| app::to_transform(&p.pass_to_part)).collect();
    let placed = app::place(&passes, &isolations, &poses, false);
    let mut moving = placed.get(pass - 1).ok_or(format!("{name} has no pass {pass}"))?.clone();
    moving.transform = Transform::default();
    let (source, target) = app::align_clouds(&moving, &placed[0]);
    let t0 = Instant::now();
    let r = scancraft_align::align_robust(&source, &target, &scancraft_align::RobustConfig::default()).map_err(|e| format!("{name}: {e}"))?;
    let seconds = t0.elapsed().as_secs_f32();
    let points: Vec<Vec3> = probe(&source.points, 5000);
    let error = |t: &Transform| Agreement::between(t, &poses[pass - 1], &points);
    if candidates {
        for c in std::iter::once(&r.best).chain(&r.candidates).chain(&r.alternatives) {
            let (e, q) = (error(&c.alignment.transform), &c.alignment.quality);
            println!("    {:7.2} deg {:7.2} mm score {:.4} {:9} overlap {:.3} rmse {:.3} fine {:.3}/{:.3} below {:.3} {:?}", e.rotation_deg, e.offset_mm, c.score(), c.verdict().label(), q.overlap, q.rmse_mm, c.fine.conflict, c.reverse_fine.conflict, q.below_support, c.symmetry);
        }
    }
    Ok(Outcome {
        error: error(&r.transform()),
        verdict: r.verdict(),
        settled: r.verdict() == Verdict::Good && r.consistent && !r.ambiguous(),
        ambiguity: r.ambiguity.map(|a| a.ratio),
        offered: offers(&r, &source.points).iter().any(|t| near(&error(t))),
        seconds,
    })
}

/// Runs every case, prints the table and returns the cases that missed their expected outcome.
pub fn run(root: &Path, candidates: bool) -> Vec<String> {
    println!("| scene | pass | expected | error | verdict | ambiguous | offered | s | |");
    println!("| --- | --- | --- | --- | --- | --- | --- | --- | --- |");
    let mut missed = Vec::new();
    for (name, pass, expect) in CASES {
        match place(root, name, pass, candidates) {
            Ok(o) => {
                let ok = o.meets(expect);
                println!(
                    "| {name} | {pass} | {expect:?} | {:.2} deg / {:.2} mm | {} | {} | {} | {:.2} | {} |",
                    o.error.rotation_deg,
                    o.error.offset_mm,
                    o.verdict.label(),
                    o.ambiguity.map_or("no".into(), |a| format!("{a:.2}")),
                    if o.offered { "yes" } else { "no" },
                    o.seconds,
                    if ok { "ok" } else { "MISSED" }
                );
                if !ok {
                    missed.push(format!("{name} pass {pass}: {o:?}"));
                }
            }
            Err(e) => {
                println!("| {name} | {pass} | {expect:?} | {e} | | | | | MISSED |");
                missed.push(e);
            }
        }
    }
    missed
}

#[allow(dead_code)]
fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(root) = args.iter().find(|a| !a.starts_with("--")) else {
        eprintln!("usage: synth_near_ties <data dir> [--check] [--candidates]");
        std::process::exit(2);
    };
    let missed = run(Path::new(root), args.iter().any(|a| a == "--candidates"));
    if !missed.is_empty() {
        eprintln!("\nnot as expected:\n{}", missed.join("\n"));
        if args.iter().any(|a| a == "--check") {
            std::process::exit(1);
        }
    }
}
