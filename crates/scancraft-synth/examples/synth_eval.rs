//! Runs every synthetic scene through the app's pipeline with the app's default settings
//! (Import Scan with the marker lists, object isolation, passes at their true poses, Merge,
//! Reconstruct, Make Solid) and measures both meshes against the truth.
//!
//! ```text
//! cargo run --release -p scancraft-synth --example synth_eval -- <data dir> <out dir> [filter[,filter...]] [--no-align] [--no-solid] [--whole-scene] [--truth-isolation] [--drop-strays] [--fault-free] [--clean-input] [--detail X] [--cell MM] [--jobs N|auto]
//! ```
//!
//! Not the app (to measure the meshers alone): `--truth-isolation` drops the table and clutter by
//! the generator's labels, `--drop-strays` also the laser strays, `--fault-free` scans the scene
//! again in memory without its pass faults (depth bias, offset, pose error), `--clean-input` is
//! all three; `--detail X` sets Reconstruct's support radius in point spacings (app: 3),
//! `--cell MM` its cell size (app: 0.7).
//!
//! `--jobs N` runs N scenes at once (each still in its own child process); `--jobs auto` (see
//! [`auto_jobs`]) sizes N from the CPUs and the free memory. Results, printed lines, `results.json`
//! and `results.txt` stay in catalogue order, but the times in them (`*.seconds`, `peak_mb`) are
//! only comparable between runs with the same job count: use `--jobs 1` (the default) for timings.
//!
//! Each scene runs in a child process of its own (so its peak memory is its own and a crash
//! does not stop the rest). Per scene `<out>/<scene>/` gets `eval.json` (everything measured),
//! `reconstruct.ply` and `solid.ply` (vertex property `dev` = signed distance to the true part)
//! `merged.ply` (the merged points, with `dev`) and `prepared.ply` (Reconstruct's input after its
//! prepare step, with normals and observation counts). The run writes `<out>/results.json` and a
//! table `<out>/results.txt`. Renders: `scripts/render_features.py <data dir> <out dir>`.

use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};

use scancraft_synth::eval::{summary_line, MeshEval};
use scancraft_synth::run::{run_scene_dir, write_dev_mesh, write_dev_points, RunOptions, SceneResult};

/// The memory one scene's own process needs at its peak (MB), with room over the measured
/// maximum: `own_laser_shell` 592-672 MB on 2026-12-22 (0.35 mm cells and a 0.3 mm merge); on
/// 2026-11-30 with `/usr/bin/time -v` `shell_two_pass` 414 MB, `shell_on_rim` 289, `flat_vents`
/// 238, `cylinder_r65_markers` 219 (`--truth-isolation --no-align`). `--jobs auto` keeps this much free for every scene it starts
/// at once, plus [`MEMORY_RESERVE_MB`] for the rest of the machine.
const SCENE_PEAK_MB: f64 = 800.0;

/// Memory kept free besides the scenes' own peaks (MB): the app test binary, the OS's caches, and
/// the machine's other work while the evaluation runs.
const MEMORY_RESERVE_MB: f64 = 1_024.0;

/// Free memory (MB): `MemAvailable` on Linux; `None` elsewhere (then `--jobs auto` uses the CPUs).
fn mem_available_mb() -> Option<f64> {
    let text = std::fs::read_to_string("/proc/meminfo").ok()?;
    let kb: f64 = text.lines().find_map(|l| l.strip_prefix("MemAvailable:"))?.split_whitespace().next()?.parse().ok()?;
    Some(kb / 1024.0)
}

/// The `--jobs auto` count: the CPUs, fewer when the free memory cannot hold that many scene
/// processes (each peaks at about [`SCENE_PEAK_MB`]). Never below 1.
fn auto_jobs() -> usize {
    let cpus = std::thread::available_parallelism().map_or(1, |n| n.get());
    match mem_available_mb() {
        Some(mem) => {
            let by_mem = ((mem - MEMORY_RESERVE_MB) / SCENE_PEAK_MB).floor().max(1.0) as usize;
            cpus.min(by_mem).max(1)
        }
        None => cpus.max(1),
    }
}

/// `--jobs N` / `--jobs auto`; 1 (one scene at a time) when the flag is absent.
fn job_count(args: &[String]) -> usize {
    let Some(i) = args.iter().position(|a| a == "--jobs") else { return 1 };
    match args.get(i + 1).map(String::as_str) {
        Some("auto") => auto_jobs(),
        Some(v) => match v.parse::<usize>() {
            Ok(n) if n >= 1 => n,
            _ => {
                eprintln!("--jobs needs a positive number or auto");
                std::process::exit(2);
            }
        },
        None => {
            eprintln!("--jobs needs a positive number or auto");
            std::process::exit(2);
        }
    }
}

/// One scene's outcome: its wall time and result (or the failure as the result's error).
type Outcome = (f64, SceneResult);

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.first().map(String::as_str) == Some("--one") {
        let (Some(dir), Some(out)) = (args.get(1), args.get(2)) else { std::process::exit(2) };
        let options = RunOptions::from_args(&args);
        one(Path::new(dir), Path::new(out), &options);
        return;
    }
    // These take a value.
    const VALUE_FLAGS: [&str; 3] = ["--detail", "--cell", "--jobs"];
    let positional: Vec<&String> = args.iter().enumerate().filter(|(i, a)| !a.starts_with("--") && (*i == 0 || !VALUE_FLAGS.contains(&args[*i - 1].as_str()))).map(|(_, a)| a).collect();
    let (Some(data), Some(out)) = (positional.first(), positional.get(1)) else {
        eprintln!("usage: synth_eval <data dir> <out dir> [filter[,filter...]] [--no-align] [--no-solid] [--whole-scene] [--truth-isolation] [--drop-strays] [--fault-free] [--clean-input] [--detail X] [--cell MM] [--jobs N|auto]");
        std::process::exit(2);
    };
    let jobs = job_count(&args);
    let filter = positional.get(2).map(|s| s.as_str()).unwrap_or("");
    let (data, out) = (PathBuf::from(data), PathBuf::from(out));
    std::fs::create_dir_all(&out).expect("create the out dir");
    let mut scenes: Vec<PathBuf> = std::fs::read_dir(&data).expect("read the data dir").flatten().map(|e| e.path()).filter(|p| p.join("truth.json").is_file()).collect();
    scenes.sort();
    // Catalogue order when the index is there.
    if let Ok(index) = std::fs::read_to_string(data.join("index.json")) {
        if let Ok(v) = serde_json::from_str::<serde_json::Value>(&index) {
            let names: Vec<String> = v.get("scenes").and_then(|s| s.as_array()).map(|a| a.iter().filter_map(|s| s.get("name").and_then(|n| n.as_str()).map(String::from)).collect()).unwrap_or_default();
            scenes.sort_by_key(|p| names.iter().position(|n| p.file_name().is_some_and(|f| f.to_string_lossy() == *n)).unwrap_or(usize::MAX));
        }
    }
    // Comma-separated: a scene runs when its name contains any of them.
    let filters: Vec<&str> = filter.split(',').collect();
    let scenes: Vec<PathBuf> = scenes.into_iter().filter(|p| p.file_name().is_some_and(|n| filters.iter().any(|f| n.to_string_lossy().contains(f)))).collect();
    let exe = std::env::current_exe().expect("own path");
    let passthrough = RunOptions::from_args(&args).to_args();
    let asked = args.iter().position(|a| a == "--jobs").and_then(|i| args.get(i + 1)).map(String::as_str).unwrap_or("1");
    let jobs = jobs.min(scenes.len()).max(1);
    if jobs > 1 {
        let how = if asked == "auto" { format!("--jobs auto chose {jobs}") } else { format!("--jobs {asked}") };
        println!("note: {jobs} scenes at once ({how}); times (seconds, peak memory) are not comparable to a --jobs 1 run");
    }
    let mut results = Vec::new();
    if jobs == 1 {
        // One at a time: printed as each scene ends, as this tool always did.
        for dir in &scenes {
            let (seconds, res) = run_one(dir, &out, &exe, &passthrough);
            print_scene(&res, seconds);
            results.push(res);
        }
    } else {
        for (seconds, res) in run_scenes(&scenes, &out, &exe, &passthrough, jobs) {
            // Catalogue order: the scenes finish in whatever order, the report keeps the run order.
            print_scene(&res, seconds);
            results.push(res);
        }
    }
    // The job count rides along in each result so a later comparison knows whether its times are
    // comparable (`jobs` = 1) or not.
    let values: Vec<serde_json::Value> = results
        .iter()
        .map(|r| {
            let mut v = serde_json::to_value(r).expect("a scene result");
            v["jobs"] = serde_json::json!(jobs);
            v
        })
        .collect();
    std::fs::write(out.join("results.json"), serde_json::to_string_pretty(&values).unwrap()).unwrap();
    std::fs::write(out.join("results.txt"), table(&results)).unwrap();
    println!("wrote {}", out.join("results.txt").display());
}

/// Runs one scene in a child process of its own; its wall time and result.
fn run_one(dir: &Path, out: &Path, exe: &Path, passthrough: &[String]) -> Outcome {
    let name = dir.file_name().unwrap().to_string_lossy().to_string();
    let scene_out = out.join(&name);
    std::fs::create_dir_all(&scene_out).unwrap();
    let t = std::time::Instant::now();
    let status = Command::new(exe).arg("--one").arg(dir).arg(&scene_out).args(passthrough).status();
    let seconds = t.elapsed().as_secs_f64();
    let file = scene_out.join("eval.json");
    let res: SceneResult = match (status, std::fs::read_to_string(&file)) {
        (Ok(s), Ok(text)) if s.success() => serde_json::from_str(&text).expect("eval.json"),
        (s, _) => SceneResult { scene: name.clone(), error: Some(format!("the scene's run failed: {s:?}")), ..Default::default() },
    };
    (seconds, res)
}

/// Runs every scene in a child process of its own, `jobs` of them at once, and returns their
/// outcomes in the order of `scenes` (whatever order they finished in).
fn run_scenes(scenes: &[PathBuf], out: &Path, exe: &Path, passthrough: &[String], jobs: usize) -> Vec<Outcome> {
    let next = AtomicUsize::new(0);
    let slots: Vec<std::sync::Mutex<Option<Outcome>>> = scenes.iter().map(|_| std::sync::Mutex::new(None)).collect();
    std::thread::scope(|scope| {
        for _ in 0..jobs {
            scope.spawn(|| loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                let Some(dir) = scenes.get(i) else { break };
                *slots[i].lock().unwrap() = Some(run_one(dir, out, exe, passthrough));
            });
        }
    });
    slots.into_iter().map(|m| m.into_inner().unwrap().expect("every scene was run")).collect()
}

/// The per-scene lines of the report (separate from `table`'s summary).
fn print_scene(res: &SceneResult, seconds: f64) {
    println!("{} ({seconds:.0} s)", res.scene);
    for m in &res.evals {
        println!("  {:12} {}", m.mesh, summary_line(m));
    }
    if let Some(e) = &res.error {
        println!("  ERROR {e}");
    }
}

fn one(dir: &Path, out: &Path, options: &RunOptions) {
    let (res, truth, outputs) = match run_scene_dir(dir, options) {
        Ok(r) => r,
        Err(e) => {
            let res = SceneResult { scene: dir.file_name().unwrap().to_string_lossy().into(), error: Some(e), ..Default::default() };
            std::fs::write(out.join("eval.json"), serde_json::to_string_pretty(&res).unwrap()).unwrap();
            return;
        }
    };
    if let Some(o) = outputs {
        write_dev_mesh(&out.join("reconstruct.ply"), &o.reconstruct, &truth).expect("write reconstruct.ply");
        if let Some(s) = &o.solid {
            write_dev_mesh(&out.join("solid.ply"), s, &truth).expect("write solid.ply");
        }
        write_dev_points(&out.join("merged.ply"), &o.merged, &truth).expect("write merged.ply");
        // Reconstruct's own input, for re-meshing without the pipeline (`synth_loops --remesh`).
        scancraft_io::save_ply_binary(&o.prepared, out.join("prepared.ply")).expect("write prepared.ply");
    }
    std::fs::write(out.join("eval.json"), serde_json::to_string_pretty(&res).unwrap()).unwrap();
}

fn cell(m: Option<&MeshEval>, solid: bool) -> String {
    let Some(m) = m else { return format!("{:>52}", "-") };
    let g = &m.global;
    let topo = if solid { format!("{}{} g{}", if m.topology.watertight { "W" } else { "open" }, if m.topology.components > 1 { format!(" c{}", m.topology.components) } else { String::new() }, m.topology.genus) } else { format!("loops {}", m.topology.boundary_loops) };
    format!(
        "{:>5.3} {:>5.3} {:>5.3} {:>5.1}% {:>4}/{:<4} {:>2}/{:<2} {:>12}{}",
        g.out_to_truth.rms_mm,
        g.out_to_truth.p99_mm,
        g.truth_to_out.p99_mm,
        100.0 * g.missing_share,
        m.probes_passed,
        m.probes,
        m.features.len() - m.features_failed(),
        m.features.len(),
        topo,
        if g.unseen_area_mm2 > 50.0 { format!(" unseen {:.0} mm² rms {:.2}", g.unseen_area_mm2, g.out_to_truth_unseen.rms_mm) } else { String::new() }
    )
}

fn table(results: &[SceneResult]) -> String {
    let mut s = String::new();
    s.push_str("Synthetic scenes through the app's pipeline (defaults; passes at their true poses)\n");
    s.push_str("o->t: output->truth (area weighted, vertices within 0.75 mm of a measured point) rms / p99; t->o: truth->output p99 over the seen surface; miss: seen surface with no mesh within 1 mm\n");
    s.push_str("probes: truth.json probes passed; feat: features without a failure; W = watertight, c = components, g = genus (truth genus in brackets)\n\n");
    s.push_str(&format!(
        "{:28} {:>8} | {:^52} | {:^52} | {:>5} {:>5} {:>6} | {}\n",
        "scene", "points", "RECONSTRUCT  o->t rms  p99  t->o p99  miss  probes  feat  topo", "MAKE SOLID  o->t rms  p99  t->o p99  miss  probes  feat  topo", "rec s", "sol s", "peakMB", "align (deg / mm)"
    ));
    for r in results {
        let pts: usize = r.passes.iter().map(|p| p.points).sum();
        let align: Vec<String> = r
            .alignment
            .iter()
            .map(|a| match (&a.error, a.rotation_error_deg, a.translation_rms_mm) {
                (Some(e), _, _) => format!("P{}: failed ({})", a.pass, e.chars().take(30).collect::<String>()),
                (_, Some(d), Some(t)) => format!("P{}: {d:.2}/{t:.2}{}", a.pass, a.ambiguity_ratio.map_or(String::new(), |r| format!(" ambiguous {r:.2}"))),
                _ => format!("P{}: ?", a.pass),
            })
            .collect();
        let tg = r.truth_topology.as_ref().map_or(String::new(), |t| format!(" [g{}]", t.genus));
        s.push_str(&format!(
            "{:28} {:>8} | {} | {}{} | {:>5.1} {:>5.1} {:>6.0} | {}\n",
            r.scene,
            pts,
            cell(r.eval("reconstruct"), false),
            cell(r.eval("solid"), true),
            tg,
            r.reconstruct.seconds,
            r.solid.seconds,
            r.peak_mb.unwrap_or(0.0),
            align.join(", ")
        ));
        if let Some(e) = &r.error {
            s.push_str(&format!("    ERROR {e}\n"));
        }
    }
    s.push_str("\nIsolation (points dropped by label part / sticker / table / stray; fallback = everything kept)\n");
    for r in results {
        for p in &r.passes {
            let d = p.dropped_by_label;
            if d.iter().any(|x| *x > 0) || p.isolation_fallback {
                s.push_str(&format!("  {:28} pass {}: kept {} of {}{}; dropped {} / {} / {} / {}\n", r.scene, p.id, p.isolation_kept, p.points, if p.isolation_fallback { " (fallback)" } else { "" }, d[0], d[1], d[2], d[3]));
            }
        }
    }
    s.push_str("\nFailures (feature: reasons) and the render to look at\n");
    for r in results {
        for m in &r.evals {
            for f in m.features.iter().filter(|f| !f.fails.is_empty()) {
                s.push_str(&format!("  {:28} {:11} {:24} {:14} {}  [img/{}__{}.png]\n", r.scene, m.mesh, f.id, f.kind, f.fails.join("; "), r.scene, f.id));
            }
            if let Some(po) = &m.pass_offset {
                if po.get("handled").and_then(|h| h.as_bool()) == Some(false) {
                    s.push_str(&format!(
                        "  {:28} {:11} {:24} {:14} step {} mm between pass-1-only, overlap and other-pass surface; worst group {} mm off the truth\n",
                        r.scene,
                        m.mesh,
                        "(passes)",
                        "pass_offset",
                        po.get("step_mm").cloned().unwrap_or_default(),
                        po.get("bias_mm").cloned().unwrap_or_default()
                    ));
                }
            }
        }
    }
    s
}
