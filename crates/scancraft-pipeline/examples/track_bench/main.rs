//! Tracking benchmark: every tracking mode on simulated passes with realistic noise, scored
//! against the simulator's exact truth. Results go to a JSON file that `tools/eval/track_compare.py`
//! compares. Normally run through `tools/eval/track.sh`; see `tools/eval/TRACKING.md`.
//!
//! `track_bench --out FILE [--quick] [--cases A,B] [--jobs N] [--seed N] [--fault NAME]
//!  [--tune SPEC] [--trace DIR] [--passes DIR] [--list]`
//!
//! `--passes DIR` also writes every finished Feature and Color pass to `DIR/seed-N/CASE/`.
//! `track_bench --refine DIR --out FILE [--cases A,B] [--jobs N]` tracks nothing: it reads such
//! passes, refines them with `scancraft-refine` and writes the scores before and after.
//! `--study DIR --out CSV` measures on such passes how far the registration of two frames can be
//! trusted.

#[allow(dead_code)]
mod cases;
#[allow(dead_code)]
mod metrics;
#[allow(dead_code)]
mod noise;
#[path = "../../../scancraft-refine/examples/support/pass_files.rs"]
mod pass_files;
#[allow(dead_code)]
mod passes;
mod study;
mod hybrid_speed;

use cases::{CapturedMap, Case, Fault, Group, Motion, RunSettings, Scene, SceneFacts, Track};
use scancraft_core::SensorFrame;
use serde_json::{json, Value};
use std::collections::{HashMap, HashSet};
use std::path::PathBuf;
use std::sync::{Arc, Condvar, Mutex, OnceLock};
use std::time::Instant;

struct Args {
    out: PathBuf,
    quick: bool,
    only: Option<Vec<String>>,
    jobs: usize,
    trace: Option<PathBuf>,
    passes: Option<PathBuf>,
    refine: Option<PathBuf>,
    study: Option<PathBuf>,
    settings: RunSettings,
}

fn cores() -> usize {
    std::thread::available_parallelism().map_or(1, |n| n.get())
}

fn parse_args() -> Result<Option<Args>, String> {
    let mut out = None;
    let mut args = Args {
        out: PathBuf::new(),
        quick: false,
        only: None,
        jobs: cores(),
        trace: None,
        passes: None,
        refine: None,
        study: None,
        settings: RunSettings {
            seed: 1,
            ..Default::default()
        },
    };
    let mut it = std::env::args().skip(1);
    while let Some(arg) = it.next() {
        let mut value = || it.next().ok_or(format!("{arg} needs a value"));
        let number = |v: String| {
            v.parse::<u64>()
                .map_err(|_| format!("'{v}' is not a number"))
        };
        match arg.as_str() {
            "--out" => out = Some(PathBuf::from(value()?)),
            "--quick" => args.quick = true,
            "--cases" => {
                args.only = Some(
                    value()?
                        .split(',')
                        .filter(|s| !s.is_empty())
                        .map(String::from)
                        .collect(),
                )
            }
            "--jobs" => args.jobs = (number(value()?)? as usize).max(1),
            "--seed" => args.settings.seed = number(value()?)?,
            "--fault" => args.settings.fault = Some(Fault::parse(&value()?)?),
            "--tune" => args.settings.tune = Some(value()?),
            "--trace" => args.trace = Some(PathBuf::from(value()?)),
            "--passes" => args.passes = Some(PathBuf::from(value()?)),
            "--refine" => args.refine = Some(PathBuf::from(value()?)),
            "--study" => args.study = Some(PathBuf::from(value()?)),
            "--list" => {
                for c in cases::all_cases().iter().chain(&cases::extra_cases()) {
                    println!("{}{}", c.name, if c.quick { " (quick)" } else { "" });
                }
                return Ok(None);
            }
            other => return Err(format!("unknown option '{other}'")),
        }
    }
    if let Some(spec) = &args.settings.tune {
        cases::check_tune(spec)?;
    }
    args.out = out.ok_or("--out FILE is required")?;
    Ok(Some(args))
}

fn select(args: &Args) -> Result<Vec<Case>, String> {
    let all = cases::all_cases();
    let Some(only) = &args.only else {
        return Ok(all.into_iter().filter(|c| c.quick || !args.quick).collect());
    };
    let mut known: Vec<Case> = all.into_iter().chain(cases::extra_cases()).collect();
    // Any case can be named with `-clean`: is it the noise, or the motion itself?
    let clean: Vec<Case> = known
        .iter()
        .filter(|c| c.noisy)
        .map(|c| Case {
            name: format!("{}-clean", c.name),
            noisy: false,
            quick: false,
            ..c.clone()
        })
        .collect();
    let extra: Vec<Case> = clean
        .into_iter()
        .filter(|c| !known.iter().any(|k| k.name == c.name))
        .collect();
    known.extend(extra);
    if let Some(bad) = only.iter().find(|n| !known.iter().any(|c| c.name == **n)) {
        return Err(format!("no case '{bad}' (see --list)"));
    }
    Ok(known
        .into_iter()
        .filter(|c| only.contains(&c.name))
        .collect())
}

fn main() {
    if std::env::args().nth(1).as_deref() == Some("--hybrid-speed") {
        hybrid_speed::run();
        return;
    }
    let parsed = match parse_args() {
        Ok(Some(Args {
            refine: Some(dir),
            out,
            only,
            jobs,
            ..
        })) => {
            if let Err(e) = refine_saved(&dir, &out, only.as_deref(), jobs) {
                eprintln!("track_bench: {e}");
                std::process::exit(2);
            }
            return;
        }
        Ok(Some(Args {
            study: Some(dir),
            out,
            only,
            ..
        })) => {
            if let Err(e) = study::study(&dir, &out, only.as_deref()) {
                eprintln!("track_bench: {e}");
                std::process::exit(2);
            }
            return;
        }
        other => other,
    };
    let args = match parsed.and_then(|a| a.map(|a| select(&a).map(|c| (a, c))).transpose()) {
        Ok(Some(a)) => a,
        Ok(None) => return,
        Err(e) => {
            eprintln!("track_bench: {e}");
            std::process::exit(2);
        }
    };
    let (args, selected) = args;
    let start = Instant::now();
    let results = run(&selected, &args);
    let seconds = start.elapsed().as_secs_f64();

    let failed: Vec<&str> = results
        .cases
        .iter()
        .filter(|c| !c["error"].is_null())
        .filter_map(|c| c["name"].as_str())
        .collect();
    let name_of = |fault: Fault| Fault::ALL.iter().find(|f| f.1 == fault).map(|f| f.0);
    let env = |name: &str| std::env::var(name).ok().filter(|v| !v.is_empty());
    let json = json!({
        "tool": "track_bench",
        "format": 2,
        "commit": env("TRACK_BENCH_COMMIT").unwrap_or_else(|| "unknown".into()),
        "dirty": env("TRACK_BENCH_DIRTY").map(|v| v == "true"),
        "mode": if args.only.is_some() { "cases" } else if args.quick { "quick" } else { "full" },
        "seed": args.settings.seed,
        "jobs": args.jobs,
        "cores": cores(),
        "os": std::env::consts::OS,
        "noise": noise::settings_json(),
        "lost_patience": cases::LOST_PATIENCE,
        "lost_stride": cases::LOST_STRIDE,
        "tune": args.settings.tune,
        "fault": args.settings.fault.and_then(name_of),
        "seconds": seconds,
        "busy_seconds": results.busy,
        "peak_memory_mb": peak_memory_mb(),
        "motions": results.motions,
        "cases": results.cases,
    });
    let text = serde_json::to_string_pretty(&json).expect("plain JSON") + "\n";
    if let Err(e) = std::fs::write(&args.out, text) {
        eprintln!("track_bench: cannot write {}: {e}", args.out.display());
        std::process::exit(2);
    }
    println!(
        "{} cases in {seconds:.0} s with {} jobs on {} cores",
        results.cases.len(),
        args.jobs,
        cores()
    );
    println!("(times are only comparable between runs with --jobs 1 on the same kind of machine)");
    if !failed.is_empty() {
        eprintln!("track_bench: no result for {}", failed.join(", "));
        std::process::exit(1);
    }
}

/// `--refine`: refines the passes below `dir` and writes their scores before and after.
fn refine_saved(
    dir: &std::path::Path,
    out: &std::path::Path,
    only: Option<&[String]>,
    jobs: usize,
) -> Result<(), String> {
    let results = passes::refine_all(dir, only, jobs)?;
    let json = json!({ "tool": "track_bench --refine", "cores": cores(), "jobs": jobs, "passes": results, "peak_memory_mb": peak_memory_mb() });
    let text = serde_json::to_string_pretty(&json).expect("plain JSON") + "\n";
    std::fs::write(out, text).map_err(|e| format!("cannot write {}: {e}", out.display()))
}

/// The process's largest resident memory (Linux only).
fn peak_memory_mb() -> Option<u64> {
    let status = std::fs::read_to_string("/proc/self/status").ok()?;
    let line = status.lines().find(|l| l.starts_with("VmHWM:"))?;
    Some(line.split_whitespace().nth(1)?.parse::<u64>().ok()? / 1024)
}

// ------------------------------------------------------------------------------------- schedule

struct Results {
    motions: Value,
    cases: Vec<Value>,
    /// Thread time by kind of work, seconds.
    busy: Value,
}

/// Rendered motions are large (200 frames are about 460 MB), so only this many groups are held at
/// a time.
const GROUPS_IN_MEMORY: usize = 3;

struct Rendered {
    group: Group,
    frames: Vec<OnceLock<SensorFrame>>,
}

impl Rendered {
    fn scene<'a>(&'a self, motion: &'a Motion) -> Scene<'a> {
        let frames = self
            .group
            .order(motion.name)
            .iter()
            .map(|&i| self.frames[i].get().expect("rendered"))
            .collect();
        Scene::new(motion, frames)
    }
}

struct GroupState {
    name: &'static str,
    data: Option<Arc<Rendered>>,
    /// Next frame to render, and frames not finished yet.
    next: usize,
    open: usize,
    /// Cases and map captures that still need the frames.
    users: usize,
}

struct State {
    groups: Vec<GroupState>,
    /// Motions whose facts nobody has started on, and the finished facts.
    facts_todo: Vec<Motion>,
    facts: HashMap<&'static str, Arc<SceneFacts>>,
    captures_todo: Vec<(&'static str, bool)>,
    maps: HashMap<(&'static str, bool), Arc<CapturedMap>>,
    cases_todo: Vec<usize>,
    results: Vec<Option<Value>>,
    busy: [f64; 4],
}

enum Task {
    Render(Arc<Rendered>, usize, usize),
    Facts(Arc<Rendered>, Box<Motion>),
    Capture(Arc<Rendered>, (&'static str, bool)),
    Case(
        Arc<Rendered>,
        usize,
        Arc<SceneFacts>,
        Option<Arc<CapturedMap>>,
    ),
}

const KINDS: [&str; 4] = ["render", "scene_facts", "map_capture", "cases"];

fn map_key(case: &Case) -> Option<(&'static str, bool)> {
    match case.track {
        Track::GlobalCaptured(m) => Some((m, case.noisy)),
        _ => None,
    }
}

impl State {
    fn new(cases: &[Case], motions: &[Motion]) -> Self {
        let group_of = |motion: &str| {
            motions
                .iter()
                .find(|m| m.name == motion)
                .expect("selected")
                .group
        };
        let mut captures: Vec<(&'static str, bool)> = Vec::new();
        for key in cases.iter().filter_map(map_key) {
            if !captures.contains(&key) {
                captures.push(key);
            }
        }
        let mut groups: Vec<GroupState> = Vec::new();
        for m in motions {
            if !groups.iter().any(|g| g.name == m.group) {
                let users = cases
                    .iter()
                    .map(|c| c.motion)
                    .chain(captures.iter().map(|c| c.0))
                    .chain(motions.iter().map(|m| m.name))
                    .filter(|m2| group_of(m2) == m.group)
                    .count();
                groups.push(GroupState {
                    name: m.group,
                    data: None,
                    next: 0,
                    open: 0,
                    users,
                });
            }
        }
        Self {
            groups,
            facts_todo: motions.to_vec(),
            facts: HashMap::new(),
            captures_todo: captures,
            maps: HashMap::new(),
            cases_todo: (0..cases.len()).collect(),
            results: vec![None; cases.len()],
            busy: [0.0; 4],
        }
    }

    /// The frames of a motion, once all are rendered.
    fn ready(&self, group: &str) -> Option<Arc<Rendered>> {
        self.groups
            .iter()
            .find(|g| g.name == group && g.open == 0)
            .and_then(|g| g.data.clone())
    }

    fn next(&mut self, cases: &[Case], motions: &[Motion]) -> Option<Task> {
        let motion = |name: &str| motions.iter().find(|m| m.name == name).expect("selected");
        for (i, m) in self.facts_todo.iter().enumerate() {
            if let Some(data) = self.ready(m.group) {
                return Some(Task::Facts(data, Box::new(self.facts_todo.remove(i))));
            }
        }
        for (i, key) in self.captures_todo.iter().enumerate() {
            if let Some(data) = self.ready(motion(key.0).group) {
                return Some(Task::Capture(data, self.captures_todo.remove(i)));
            }
        }
        for (at, &i) in self.cases_todo.iter().enumerate() {
            let case = &cases[i];
            let map = map_key(case).map(|k| self.maps.get(&k).cloned());
            if let (Some(data), Some(facts), false) = (
                self.ready(motion(case.motion).group),
                self.facts.get(case.motion).cloned(),
                matches!(map, Some(None)),
            ) {
                self.cases_todo.remove(at);
                return Some(Task::Case(data, i, facts, map.flatten()));
            }
        }
        for (i, g) in self.groups.iter_mut().enumerate() {
            if let Some(data) = &g.data {
                if g.next < data.group.len() {
                    g.next += 1;
                    return Some(Task::Render(data.clone(), i, g.next - 1));
                }
            }
        }
        if self.groups.iter().filter(|g| g.data.is_some()).count() < GROUPS_IN_MEMORY {
            let (i, g) = self
                .groups
                .iter_mut()
                .enumerate()
                .find(|(_, g)| g.data.is_none() && g.users > 0)?;
            let group = Group::new(g.name, motions);
            let frames = (0..group.len()).map(|_| OnceLock::new()).collect();
            g.open = group.len();
            g.next = 1;
            let data = Arc::new(Rendered { group, frames });
            g.data = Some(data.clone());
            return Some(Task::Render(data, i, 0));
        }
        None
    }

    fn finished(&self) -> bool {
        self.results.iter().all(Option::is_some)
    }

    /// One user of a group's frames is done; the last one frees them.
    fn release(&mut self, group: &str) {
        let g = self
            .groups
            .iter_mut()
            .find(|g| g.name == group)
            .expect("known group");
        g.users -= 1;
        if g.users == 0 {
            g.data = None;
        }
    }
}

/// Runs `cases` on `args.jobs` threads. The result of a case never depends on the schedule: its
/// noise comes from the seed, its motion and the frame.
fn run(cases: &[Case], args: &Args) -> Results {
    let mut names: HashSet<&str> = cases.iter().map(|c| c.motion).collect();
    names.extend(cases.iter().filter_map(map_key).map(|k| k.0));
    let motions: Vec<Motion> = cases::MOTIONS
        .into_iter()
        .chain(cases::EXTRA_MOTIONS.iter().copied())
        .filter(|m| names.contains(m))
        .map(cases::motion)
        .collect();
    if let Some(dir) = &args.trace {
        if let Err(e) = std::fs::create_dir_all(dir) {
            eprintln!("track_bench: cannot create {}: {e}", dir.display());
            std::process::exit(2);
        }
    }
    let state = Mutex::new(State::new(cases, &motions));
    let changed = Condvar::new();
    let motion = |name: &str| motions.iter().find(|m| m.name == name).expect("selected");
    std::thread::scope(|scope| {
        for _ in 0..args.jobs {
            scope.spawn(|| loop {
                let task = {
                    let mut s = state.lock().unwrap();
                    loop {
                        if s.finished() {
                            changed.notify_all();
                            return;
                        }
                        if let Some(task) = s.next(cases, &motions) {
                            break task;
                        }
                        s = changed.wait(s).unwrap();
                    }
                };
                let start = Instant::now();
                let done = |kind: usize, apply: &mut dyn FnMut(&mut State)| {
                    let mut s = state.lock().unwrap();
                    s.busy[kind] += start.elapsed().as_secs_f64();
                    apply(&mut s);
                    changed.notify_all();
                };
                match task {
                    Task::Render(data, group, frame) => {
                        let _ = data.frames[frame].set(data.group.render(frame));
                        done(0, &mut |s| s.groups[group].open -= 1);
                    }
                    Task::Facts(data, m) => {
                        let facts = Arc::new(data.scene(&m).facts());
                        drop(data);
                        done(1, &mut |s| {
                            s.facts.insert(m.name, facts.clone());
                            s.release(m.group);
                        });
                    }
                    Task::Capture(data, key) => {
                        let m = motion(key.0);
                        let capture = || cases::capture_map(&data.scene(m), key.1, &args.settings);
                        let map = std::panic::catch_unwind(std::panic::AssertUnwindSafe(capture))
                            .unwrap_or_else(|_| Err("the map capture panicked".into()));
                        let map = Arc::new(map.unwrap_or_else(|e| CapturedMap {
                            map: Default::default(),
                            usable: false,
                            doubtful: true,
                            anchor: Err(e),
                        }));
                        drop(data);
                        done(2, &mut |s| {
                            s.maps.insert(key, map.clone());
                            s.release(m.group);
                        });
                    }
                    Task::Case(data, i, facts, map) => {
                        let case = &cases[i];
                        let m = motion(case.motion);
                        let result = cases::run_case_with(
                            case,
                            &data.scene(m),
                            &facts,
                            map.as_deref(),
                            &args.settings,
                            &mut |pass, tracker| match &args.passes {
                                Some(dir) => {
                                    passes::write(dir, case, m, &args.settings, pass, tracker)
                                }
                                None => Ok(()),
                            },
                        );
                        drop(data);
                        if let Some(dir) = &args.trace {
                            if let Err(e) = std::fs::write(
                                dir.join(format!("{}.csv", case.name)),
                                &result.trace,
                            ) {
                                eprintln!("track_bench: trace of {}: {e}", case.name);
                            }
                        }
                        println!(
                            "{:<34} {:>5.1} s  {}",
                            case.name,
                            start.elapsed().as_secs_f64(),
                            summary(&result.json)
                        );
                        done(3, &mut |s| {
                            s.results[i] = Some(result.json.clone());
                            s.release(m.group);
                        });
                    }
                }
            });
        }
    });
    let s = state.into_inner().unwrap();
    let motions = motions.iter().map(|m| {
        let facts = &s.facts[m.name];
        (m.name.to_string(), json!({ "scene_hash": facts.hash, "frames": m.sources.len(), "coverage_cells": facts.cells.len(), "floor": facts.floor }))
    });
    Results {
        motions: Value::Object(motions.collect()),
        cases: s.results.into_iter().flatten().collect(),
        busy: Value::Object(
            KINDS
                .iter()
                .zip(s.busy)
                .map(|(k, v)| (k.to_string(), json!(v)))
                .collect(),
        ),
    }
}

/// The line shown while the benchmark runs.
fn summary(case: &Value) -> String {
    if let Some(e) = case["error"].as_str() {
        return format!("no result: {e}");
    }
    let m = &case["metrics"];
    let f = |key: &str, digits: usize| {
        m[key]
            .as_f64()
            .map_or("-".into(), |v| format!("{v:.digits$}"))
    };
    let percent = |key: &str| {
        m[key]
            .as_f64()
            .map_or("-".into(), |v| format!("{:.1}", v * 100.0))
    };
    format!(
        "worst {} deg / {} mm, bad {}, lost {}, tracked {} %, wrong-pose {} %, surface {} / {} mm, coverage {} %, background {} %",
        f("rot_worst_deg", 2),
        f("trans_worst_mm", 1),
        f("bad_frames", 0),
        f("lost", 0),
        percent("tracked_share"),
        percent("wrong_pose_share"),
        f("surface_median_mm", 2),
        f("surface_p95_mm", 2),
        percent("coverage"),
        percent("scenery_share")
    )
}
