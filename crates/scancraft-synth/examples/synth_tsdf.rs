//! The surfel route against the TSDF on synthetic depth frames (`scancraft_synth::tsdf_compare`),
//! with the go / no-go rule of `tsdf_verdict`.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_tsdf -- --out <dir> [options]
//!   --cases 2,3,12     these cases (default: all)
//!   --levels N,R       these error levels (default: each case's own)
//!   --seeds 201-208    these seeds (default 201-208; with --calibrate 1-8)
//!   --gate             also add seeds (the next numbers) while a bound is open, up to 24 per case
//!   --report           run nothing, only judge the results in <dir> of these seeds (with --gate:
//!                      and of those it would add)
//!   --rule 12,0.2      check this few-votes rule (votes, allowed share of the surface) in place of the
//!                      calibrated one
//!   --calibrate        find the few-votes rule from the results in <dir> of seeds 1-8
//!   --any-code         also run or judge with uncommitted code, or results of different code
//!   --meshes           also write every arm's mesh to <dir>/meshes
//! ```
//!
//! Every case, level and seed writes `<dir>/case<id>-<level>-<seed>.json` when it is done, and is
//! skipped when that file exists, so an interrupted run goes on where it stopped. The table and the
//! verdict go to `<dir>/report.md` and `<dir>/verdict.json`. A folder holds results of one state of the
//! code (all `.rs` and `.toml` files and `Cargo.lock`; documents may change). `<dir>` belongs outside
//! the repository.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::time::Instant;

use scancraft_synth::tsdf_compare::{cases, run_case, Case, CaseRun, Level, Rendered, RESULT_FORMAT};
use scancraft_synth::tsdf_verdict::{calibrate, check_rule, check_sources, few_votes_failures, judged_seeds, planned, report, verdict, CaseResult, FewVotesRule};

type Task = (u32, Level, u64);

struct Args {
    out: PathBuf,
    cases: Option<Vec<u32>>,
    levels: Option<Vec<Level>>,
    seeds: Vec<u64>,
    gate: bool,
    report_only: bool,
    calibrate: bool,
    meshes: bool,
    any_code: bool,
    rule: Option<FewVotesRule>,
}

fn parse() -> Result<Args, String> {
    let mut a = Args { out: PathBuf::new(), cases: None, levels: None, seeds: vec![], gate: false, report_only: false, calibrate: false, meshes: false, any_code: false, rule: None };
    let mut it = std::env::args().skip(1);
    while let Some(arg) = it.next() {
        let mut value = || it.next().ok_or(format!("{arg} needs a value"));
        match arg.as_str() {
            "--out" => a.out = value()?.into(),
            "--cases" => a.cases = Some(value()?.split(',').map(|v| v.trim().parse().map_err(|_| format!("not a case: {v}"))).collect::<Result<_, _>>()?),
            "--levels" => {
                let level = |v: &str| [Level::N, Level::R, Level::D].into_iter().find(|l| format!("{l:?}") == v.trim()).ok_or(format!("not a level: {v}"));
                a.levels = Some(value()?.split(',').map(level).collect::<Result<_, _>>()?);
            }
            "--seeds" => a.seeds = seeds(&value()?)?,
            "--rule" => {
                let v = value()?;
                let rule = v.split_once(',').and_then(|(n, s)| Some(FewVotesRule { min_votes: n.trim().parse().ok()?, max_share: s.trim().parse().ok()? }));
                a.rule = Some(rule.ok_or(format!("not a rule: {v}"))?);
            }
            "--gate" => a.gate = true,
            "--report" => a.report_only = true,
            "--calibrate" => (a.calibrate, a.report_only) = (true, true),
            "--meshes" => a.meshes = true,
            "--any-code" => a.any_code = true,
            _ => return Err(format!("unknown option {arg}")),
        }
    }
    if a.out.as_os_str().is_empty() {
        return Err("--out <dir> is missing".into());
    }
    if a.seeds.is_empty() {
        a.seeds = if a.calibrate { 1..=8 } else { 201..=208 }.collect();
    }
    if a.calibrate && (a.gate || a.seeds.iter().any(|s| !(1..=8).contains(s))) {
        return Err("--calibrate is for seeds 1-8 only".into());
    }
    if let Some(ids) = &a.cases {
        let known: Vec<u32> = cases().iter().map(|c| c.id).collect();
        if let Some(id) = ids.iter().find(|id| !known.contains(id)) {
            return Err(format!("no case {id}; there are {known:?} (21 and 22 are a test of scancraft-tsdf)"));
        }
    }
    Ok(a)
}

/// `201-208,301` as numbers.
fn seeds(text: &str) -> Result<Vec<u64>, String> {
    let bad = |v: &str| format!("not a seed: {v}");
    let mut out = Vec::new();
    for part in text.split(',').map(str::trim) {
        let (a, b) = part.split_once('-').unwrap_or((part, part));
        out.extend(a.parse::<u64>().map_err(|_| bad(part))?..=b.parse().map_err(|_| bad(part))?);
    }
    if out.is_empty() { Err(bad(text)) } else { Ok(out) }
}

fn file(out: &Path, (case, level, seed): Task) -> PathBuf {
    out.join(format!("case{case:02}-{level:?}-{seed:04}.json"))
}

fn load(path: &Path) -> Option<CaseRun> {
    let run: CaseRun = serde_json::from_slice(&std::fs::read(path).ok()?).ok()?;
    (run.format == RESULT_FORMAT).then_some(run)
}

/// All finished runs of the wanted cases, levels and seeds in the folder.
fn load_all(a: &Args) -> Result<Vec<CaseResult>, String> {
    let seeds = judged_seeds(&a.seeds, a.gate)?;
    let files = std::fs::read_dir(&a.out).map(|d| d.flatten().map(|e| e.path()).collect::<Vec<_>>()).unwrap_or_default();
    let named = |p: &PathBuf| p.file_name().is_some_and(|n| n.to_string_lossy().starts_with("case")) && p.extension().is_some_and(|e| e == "json");
    let mut runs: Vec<CaseRun> = files.iter().filter(|p| named(p)).filter_map(|p| load(p)).collect();
    runs.retain(|r| a.cases.as_ref().is_none_or(|c| c.contains(&r.case)) && a.levels.as_ref().is_none_or(|l| l.contains(&r.level)));
    runs.retain(|r| seeds.contains(&r.seed));
    check_sources(&runs, a.any_code)?;
    Ok(CaseResult::collect(runs))
}

fn run_all(a: &Args, tasks: &BTreeSet<Task>, code: (&str, &str)) -> Result<(), String> {
    let done: Vec<(Task, CaseRun)> = tasks.iter().filter_map(|t| Some((*t, load(&file(&a.out, *t))?))).collect();
    if let Some((_, r)) = done.iter().find(|(_, r)| r.code != code.1 && !a.any_code) {
        return Err(format!("{} holds results of code {}, this is {}: use another folder", a.out.display(), r.code, code.1));
    }
    let mut open: Vec<Task> = tasks.iter().copied().filter(|t| !done.iter().any(|d| d.0 == *t)).collect();
    println!("{} of {} runs to do", open.len(), tasks.len());
    let all = cases();
    let find = |id: u32| all.iter().find(|c| c.id == id).expect("a known case");
    let meshes = a.meshes.then(|| a.out.join("meshes"));
    let (start, total, mut done) = (Instant::now(), open.len(), 0);
    while let Some(&(first, ..)) = open.first() {
        // Rendering takes longest: do everything that needs these frames.
        let model: &Case = find(first);
        let t = Instant::now();
        let rendered = Rendered::new(model);
        println!("frames of case {first} ({}): {:.0} s", model.what, t.elapsed().as_secs_f64());
        let (now, later) = open.into_iter().partition(|t| Rendered::same_frames(model, find(t.0)));
        open = later;
        let now: Vec<Task> = now;
        for task in now {
            let (id, level, seed) = task;
            let run = run_case(find(id), level, seed, &rendered, code, meshes.as_deref())?;
            // Complete files only: written aside, then moved.
            let (path, part) = (file(&a.out, task), a.out.join("writing.tmp"));
            std::fs::write(&part, serde_json::to_vec_pretty(&run).map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
            std::fs::rename(&part, &path).map_err(|e| e.to_string())?;
            done += 1;
            let cov = |arm: &str| run.arms[arm].score.cov025;
            println!(
                "[{done}/{total}, {:.0} min] case {id} {level:?} seed {seed}: {:.0} s, {} of {} frames stored, within 0.25 mm: surfels {:.1}, fine {:.1}, tsdf {:.1}",
                start.elapsed().as_secs_f64() / 60.0,
                run.seconds,
                run.stored,
                run.frames,
                cov("surfel_dense"),
                cov("surfel_fine"),
                cov("tsdf")
            );
        }
    }
    Ok(())
}

/// The commit, and a hash of all code in it (with a remark if the working files differ).
fn code() -> (String, String) {
    let git = |args: &[&str]| std::process::Command::new("git").args(args).output().ok().filter(|o| o.status.success()).map(|o| o.stdout);
    let files = [":/*.rs", ":/*.toml", ":/Cargo.lock"];
    let (Some(head), Some(list)) = (git(&["rev-parse", "--short=9", "HEAD"]), git(&["ls-tree", "-r", "--full-tree", "HEAD"])) else {
        return ("unknown".into(), "unknown".into());
    };
    let list = String::from_utf8_lossy(&list).into_owned();
    let is_code = |l: &&str| l.ends_with(".rs") || l.ends_with(".toml") || l.ends_with("Cargo.lock");
    // FNV-1a over the lines "mode type hash path" of git.
    let hash = list.lines().filter(is_code).flat_map(str::bytes).fold(0xcbf2_9ce4_8422_2325u64, |h, b| (h ^ b as u64).wrapping_mul(0x100_0000_01b3));
    let clean = git(&[&["diff", "--quiet", "HEAD", "--"][..], &files].concat()).is_some();
    let head = String::from_utf8_lossy(&head).trim().to_string();
    (head, format!("{hash:016x}{}", if clean { "" } else { " with changes" }))
}

fn run() -> Result<(), String> {
    let a = parse()?;
    std::fs::create_dir_all(&a.out).map_err(|e| format!("{}: {e}", a.out.display()))?;
    if !a.report_only {
        judged_seeds(&a.seeds, a.gate)?;
        let (commit, hash) = code();
        let code = (commit.as_str(), hash.as_str());
        if !a.any_code && (hash.contains(' ') || hash == "unknown") {
            return Err("the code is not committed: commit it, or use --any-code for a trial".into());
        }
        let mut tasks = BTreeSet::new();
        for c in cases().iter().filter(|c| a.cases.as_ref().is_none_or(|ids| ids.contains(&c.id))) {
            for &level in c.levels.iter().filter(|l| a.levels.as_ref().is_none_or(|w| w.contains(l))) {
                tasks.extend(a.seeds.iter().map(|&s| (c.id, level, s)));
            }
        }
        run_all(&a, &tasks, code)?;
        while a.gate {
            let results = load_all(&a)?;
            let mut more = BTreeSet::new();
            for ((case, level), target) in verdict(&results, &planned()).wanted_seeds() {
                let runs = &results.iter().find(|r| (r.case, r.level) == (case, level)).expect("a judged case").runs;
                let next = runs.last().expect("a run").seed + 1;
                more.extend((0..(target - runs.len()) as u64).map(|k| (case, level, next + k)));
            }
            if more.is_empty() {
                break;
            }
            run_all(&a, &more, code)?;
        }
    }

    let results = load_all(&a)?;
    if results.is_empty() {
        return Err("no results".into());
    }
    let v = verdict(&results, &planned());
    let mut text = report(&results, &v);
    for arm in v.arms.iter().filter(|x| x.voxel_mm == 0.4) {
        if a.calibrate {
            text += &format!("\nFew-frame cases in which {} fails: {:?}\n", arm.arm, few_votes_failures(arm));
            let found = calibrate(&results, arm).map_or("no rule separates the cases to refuse from case 23 and the others".into(), |(r, ratio)| format!("{r:?}, the shares are {ratio:.1} times apart"));
            text += &format!("\nFew-votes rule for {}: {found}\n", arm.arm);
        }
        let rule = a.rule.unwrap_or(FewVotesRule::FROZEN);
        let c = check_rule(rule, &results, arm);
        text += &format!("\n{rule:?} for {}: {} {c:?}\n", arm.arm, if c.passes() { "passes" } else { "FAILS" });
    }
    std::fs::write(a.out.join("report.md"), &text).map_err(|e| e.to_string())?;
    std::fs::write(a.out.join("verdict.json"), serde_json::to_vec_pretty(&v).map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
    println!("{text}");
    Ok(())
}

fn main() {
    if let Err(e) = run() {
        eprintln!("synth_tsdf: {e}");
        std::process::exit(1);
    }
}
