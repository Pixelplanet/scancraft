#!/usr/bin/env python3
"""Run the cg_probe scene matrix for the "joint or not" measurement
(docs/reports/2026-12-26-joint-or-not.md).

No tracking code is involved: this only drives the existing ignored test
`cg_probe` in crates/scancraft-pipeline/tests/colour_geometry.rs, one process
per scene and variant, so scenes run side by side.

Variants (CG_SPEC / CG_JOINT of cg_probe):
  a   off                        today's app default for Color on the turntable
                                 (apps/scancraft/src/worker.rs:215
                                 COLOUR_GEOMETRY_VERSION_FOR_NEW_PASSES = 0, mapped at
                                 worker.rs:668 through ColourGeometryOptions::for_capture_version,
                                 crates/scancraft-pipeline/src/lib.rs:1697: 0 = off)
  b   anchor,edge,joint fit_weight=3
  c   anchor,edge,joint          default weight (fit_weight 8.0, crates/scancraft-slam/src/joint.rs)
  w2  anchor,edge,joint fit_weight=2      (extra weights, step 4 of the brief)
  w5  anchor,edge,joint fit_weight=5

Usage:
  python3 tools/eval/joint_or_not.py gen > jobs.tsv
      Emit the full a/b/c matrix: the 118 baseline passes (measures 4-7 and seeds
      701-724 of docs/reports/2026-12-23-colour-s2-fix.md and
      docs/reports/2026-12-24-colour-s2-faults-visible.md), the 24 cg_review_* rows,
      the step-A table scenes at 100/150/330 ms and the open repeating-print scenes.
      Job line format: variant<TAB>frames<TAB>scene
  python3 tools/eval/joint_or_not.py gen --scenes LIST.tsv --variants w2,w5
      Emit extra-weight jobs for the scenes in LIST.tsv (frames<TAB>scene per line).
  python3 tools/eval/joint_or_not.py run < jobs.tsv
      Run the jobs, CG_PAR (default 4) at a time. Env:
        CG_BIN      test binary (default: newest target/release/deps/colour_geometry-*)
        CG_OUT      output root (default: ./joint-or-not-out); logs in logs/,
                    per-frame CSVs (CG_DUMP) in dump/<variant>/
        CG_CACHE    frame cache dir for CG_CACHE (default: $CG_OUT/cache;
                    set to "" to disable)
        CG_PAR      parallel processes (default 4)
        CG_TIMEOUT  seconds per run (default 900)
      A job whose log already contains a "test result" line is skipped, so a
      stopped run goes on where it stopped. Every run appends one line to
      status.tsv: variant, frames, scene, exit code, seconds, ok/failed/timeout,
      and the RESULT line of cg_probe.

Scene lists mirror the tests in crates/scancraft-pipeline/tests/colour_geometry.rs
(cg_centred_parts, cg_repeating_prints, cg_missing_colour_frames, the cg_review_*
tests, the step_a_* tests, step_c_repeating_print_covers) and the pass lists of
docs/reports/2026-12-23-colour-s2-fix.md section 9 (measure 7, seeds 701-724).
"""

import argparse
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

PERIODS = [100, 150, 330]

# Measure 4 (cg_centred_parts): a round part on the axis and up to 5 mm off it, with and without clutter.
M4 = [
    (60, f"{s}+off={off}+clutter={cl}")
    for s in ["H_6_230_0.3_9_0_0.3_0", "H_8_220_0.4_9_0_0.3_0"]
    for off in [0, 1, 2, 3, 5]
    for cl in [0, 1]
]

# Measure 5 (cg_repeating_prints): prints that repeat every 9, 4.5, 6, 9 (twice) and 8 mm.
M5 = [
    (40, f"H_{deg}_230_0.5_{cell}_40_0.3_0+repeat={rep}")
    for (cell, rep) in [("9", 1), ("4.5", 2), ("6", 2), ("9", 2), ("8", 3)]
    for deg in [4, 5, 6, 7]
]

# Measure 6 (cg_missing_colour_frames): every second, third and seventh frame without colour.
M6 = [
    (42, f"{s}+gap={gap}")
    for s in ["SLE", "SLO", "SLU", "H_6_230_0.3_9_30_0.3_0", "BOX+deg=6", "SC2W"]
    for gap in [2, 3, 7]
]

# Measure 7: the 36 held-out passes (docs/reports/2026-12-23-colour-s2-fix.md section 9).
M7 = [(60, n) for n in """
H_-10_250_0.45_10_30_0.4_1
H_-12_220_0.3_9_40_0.4_1
H_-4_250_0.12_9_30_0.3_1
H_-5_290_0.3_8_0_0.5_1
H_-6_210_0.3_11_30_0.3_2
H_-7_260_0.2_9_-40_0.3_2
H_-7_280_0.35_9_70_0.4_1
H_-8_230_0.25_8_25_0.2_0
H_-8_240_0.22_13_35_0.3_2
H_-9_220_0.3_10_55_0.2_0
H_1.5_240_0.25_9_60_0.3_0
H_10_240_0.5_8_35_0.3_2
H_10_300_0.35_12_50_0.4_0
H_11_235_0.35_6_50_0.3_0
H_12_220_0.5_8_40_0.2_0
H_12_240_0.25_10_20_0.3_0
H_14_230_0.35_9_25_0.3_0
H_2_250_0.3_9_20_0.5_2
H_3_230_0.25_9_40_0.3_0
H_4_320_0.4_9_55_0.3_2
H_5_230_0.22_10_50_0.4_1
H_5_280_0.2_12_30_0.5_0
H_6_200_0.25_12_15_0.2_2
H_6_230_0.2_10_0_0.3_1
H_6_240_0.18_10_20_0.3_0
H_6_350_0.6_7_-30_0.2_1
H_7_215_0.18_9_35_0.2_0
H_7_225_0.15_10_45_0.2_0
H_7_260_0.4_7_10_0.2_0
H_8_215_0.16_8_10_0.3_1
H_8_260_0.28_11_-40_0.3_2
H_8_300_0.5_8_40_0.3_0
H_8_330_0.4_8_40_0.2_0
H_9_230_0.2_11_30_0.4_1
H_9_250_0.35_8_60_0.3_1
H_9_270_0.3_7_45_0.3_0
""".split()]

# Seeds 701-724: 24 random passes, settings written down before the first run
# (docs/reports/2026-12-23-colour-s2-fix.md section 9).
SEEDS = [(60, n) for n in """
H_-10_320_0.22_6.7_20_0.26_1+clutter=1
H_-3.1_280_0.5_8.8_0_0.35_2+clutter=1
H_-4.2_225_0.5_8.1_50_0.33_1+clutter=0
H_-4_245_0.25_10.6_45_0.33_0+clutter=1
H_-5.3_275_0.23_8.6_0_0.39_1+clutter=0
H_-6.1_255_0.39_8.4_5_0.28_2+clutter=0+cut=285
H_-6_310_0.29_7.8_0_0.3_2+clutter=0+cut=340+gap=7
H_-7.3_205_0.3_7_35_0.31_0+clutter=0+gap=7
H_-7.9_310_0.37_7.4_15_0.27_1+clutter=0+cut=340
H_-8_305_0.47_9_40_0.34_2+clutter=1+cut=335
H_-9.7_310_0.5_7.8_30_0.33_0+clutter=1+gap=7
H_-9_215_0.24_9.3_15_0.48_0+clutter=1+cut=245
H_3.4_275_0.59_7.5_5_0.3_0+clutter=1+cut=305
H_4.3_220_0.55_11.5_35_0.25_1+clutter=0+cut=250
H_4.9_340_0.51_7.4_35_0.49_0+clutter=0
H_5.1_340_0.39_6.8_30_0.41_2+clutter=1+gap=7
H_5.2_305_0.27_7.7_60_0.39_2+clutter=1+gap=7
H_7.1_335_0.51_6.5_45_0.24_2+clutter=0+cut=365+gap=7
H_7.3_240_0.28_7.5_60_0.48_0+clutter=1+cut=270
H_7.9_225_0.32_9.2_20_0.24_0+clutter=0
H_9.1_220_0.21_10.6_20_0.45_2+clutter=1+gap=7
H_9.2_245_0.32_8.6_20_0.27_2+clutter=0+gap=7
H_9.2_350_0.33_7.8_60_0.5_2+clutter=0
H_9_200_0.5_11.2_35_0.34_1+clutter=1+gap=7
""".split()]

# The 24 cg_review_* rows, with the frame counts of their tests.
REVIEW = [
    (20, "H_8.5_320_0.5_9_57_0.3_2+shape=1+scale=1.24+desk=0.5+run=15+stop=100"),
    (26, "H_8.5_320_0.5_9_57_0.3_2+scale=1.24+desk=0.5+run=15+stop=100"),
    (26, "H_5_250_0.4_9_40_0.3_2+shape=1+desk=0.4+run=10+stop=100"),
    (26, "H_7_280_0.5_9_25_0.3_2+desk=0.6+run=9+stop=100"),
    (30, "BOX+deg=8+dist=300+run=9+stop=4"),
    (30, "BOX+deg=7+dist=300+run=9+stop=4"),
    (30, "BOX+deg=8+dist=280+run=8+stop=4"),
    (30, "BOX+deg=8+dist=300+run=7+stop=3"),
    (30, "H_5_230_0.5_8_40_0.3_0+repeat=3+covered=8-9"),
    (30, "H_5_230_0.5_9_40_0.3_0+repeat=3+covered=8-9"),
    (30, "H_5_230_0.5_8_40_0.3_0+shape=1+repeat=3+around=1+covered=10-11"),
    (30, "H_6_240_0.5_8_40_0.3_0+shape=1+repeat=2+around=1+covered=9-11"),
    (32, "H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-13"),
    (32, "H_8_240_0.50_7_50_0.3_0+repeat=4+around=1+covered=10-11"),
    (32, "H_7_260_0.45_8_20_0.3_0+shape=2+repeat=2+covered=12-15"),
    (32, "H_6_230_0.4_9_30_0.3_0+covered=2-3"),
    (32, "H_6_250_0.4_9_30_0.3_0+shape=1+scale=0.86+desk=0.5+covered=2-3"),
    (16, "H_6_270_0.3_9_0_0.3_0+off=0+clutter=1"),
    (16, "H_8_285_0.3_8_0_0.3_0"),
    (16, "H_6_300_0.3_9_0_0.3_0+off=0"),
    (16, "H_-5_280_0.3_9_0_0.3_0+off=0+desk=0.3"),
    (16, "H_4_270_0.4_9_30_0.3_0+shape=2+scale=0.72+desk=0.3+first=31"),
    (16, "H_4_250_0.4_9_30_0.3_0+shape=2+scale=0.72+desk=0.2"),
    (16, "H_4_230_0.4_9_30_0.3_0+shape=2+scale=0.72+desk=0.1+first=47"),
]

# The step-A table scenes (the step_a_* tests), each at 100, 150 and 330 ms a frame.
STEPA = []
for n in [1, 2, 3]:
    for p in PERIODS:
        STEPA.append((30, f"H_8_240_0.5_9_30_0.3_0+nocolour={n}+period={p}"))
for p in PERIODS:
    STEPA.append((64, f"H_8_240_0.5_9_30_0.3_0+shape=2+covered=8-14+period={p}"))
    STEPA.append((64, f"H_8_240_0.5_9_30_0.3_0+covered=8-14+period={p}"))
for p in PERIODS:
    STEPA.append((36, f"H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=17-22+period={p}"))
    STEPA.append((36, f"H_7_270_0.6_9_60_0.3_2+run=8+stop=22+first=9+covered=21-22+period={p}"))
for p in PERIODS:
    STEPA.append((66, f"H_9_270_0.6_9_60_0.3_2+shape=1+run=44+stop=22+first=45+covered=8-22+period={p}"))
for p in PERIODS:
    STEPA.append((30, f"H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered=10-16+period={p}"))
for p in PERIODS:
    STEPA.append((30, f"H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered=10-18+period={p}"))
for p in PERIODS:
    STEPA.append((24, f"H_14_270_0.6_9_50_0.3_2+shape=2+run=1+stop=8+first=3+covered=13+period={p}"))
for p in PERIODS:
    STEPA.append((24, f"H_9_270_0.5_9_30_0.3_2+run=6+stop=5+period={p}"))
for p in PERIODS:
    STEPA.append((30, f"H_6_270_0.4_9_30_0.3_2+run=11+stop=9+cont=13-20+period={p}"))
    STEPA.append((30, f"H_6_270_0.4_9_30_0.3_2+run=11+stop=9+shape=1+cont=13-20+period={p}"))

# The open scenes: the repeating prints with covers of 6-8 frames (cylinder repeat=4)
# and the vase repeat=6 with covers of 6-10 frames, each at 100/150/330 ms.
OPEN = []
for cover in ["10-15", "10-16", "10-17"]:
    for p in PERIODS:
        OPEN.append((30, f"H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+covered={cover}+period={p}"))
for cover in ["10-15", "10-16", "10-17", "10-18", "10-19"]:
    for p in PERIODS:
        OPEN.append((30, f"H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+covered={cover}+period={p}"))

SETS = [("measure4", M4), ("measure5", M5), ("measure6", M6), ("measure7", M7),
        ("seeds701_724", SEEDS), ("review", REVIEW), ("stepA", STEPA), ("open", OPEN)]

VARIANTS = {
    "a": ("off", None),
    "b": ("anchor,edge,joint", "fit_weight=3"),
    "c": ("anchor,edge,joint", None),
    "w2": ("anchor,edge,joint", "fit_weight=2"),
    "w5": ("anchor,edge,joint", "fit_weight=5"),
}


def all_scenes():
    """Every (frames, scene) of the matrix, deduplicated, with its set name."""
    seen = {}
    out = []
    for setname, scenes in SETS:
        for frames, name in scenes:
            key = (frames, name)
            if key in seen:
                continue
            seen[key] = setname
            out.append((setname, frames, name))
    return out


def cmd_gen(args):
    if args.scenes:
        scenes = []
        with open(args.scenes) as f:
            for line in f:
                line = line.rstrip("\n")
                if not line.strip():
                    continue
                frames, name = line.split("\t")
                scenes.append((int(frames), name))
    else:
        scenes = [(frames, name) for _, frames, name in all_scenes()]
    variants = args.variants.split(",") if args.variants else ["a", "b", "c"]
    for v in variants:
        if v not in VARIANTS:
            sys.exit(f"unknown variant {v}")
        for frames, name in scenes:
            print(f"{v}\t{frames}\t{name}")
    if not args.scenes:
        counts = {}
        for setname, frames, name in all_scenes():
            counts[setname] = counts.get(setname, 0) + 1
        total = sum(counts.values())
        print(f"# sets: {counts} total distinct scenes {total}", file=sys.stderr)


def find_bin():
    if os.environ.get("CG_BIN"):
        return os.environ["CG_BIN"]
    deps = os.path.join("target", "release", "deps")
    cands = [
        os.path.join(deps, f) for f in os.listdir(deps)
        if f.startswith("colour_geometry-") and os.access(os.path.join(deps, f), os.X_OK)
    ]
    if not cands:
        sys.exit("no colour_geometry test binary; build with: CARGO_INCREMENTAL=0 cargo test --release -j 4 -p scancraft-pipeline --test colour_geometry --no-run")
    return max(cands, key=os.path.getmtime)


def run_one(job, binpath, out, cache, timeout):
    variant, frames, scene = job
    spec, joint = VARIANTS[variant]
    log = os.path.join(out, "logs", f"{variant}__{scene}.log")
    if os.path.exists(log):
        with open(log, errors="replace") as f:
            if "test result:" in f.read():
                return (job, "skipped", 0.0, "")
    os.makedirs(os.path.dirname(log), exist_ok=True)
    dump = os.path.join(out, "dump", variant)
    os.makedirs(dump, exist_ok=True)
    env = dict(os.environ)
    env.update({"CG_SCENE": scene, "CG_SPEC": spec, "CG_FRAMES": str(frames), "CG_DUMP": dump})
    if joint:
        env["CG_JOINT"] = joint
    else:
        env.pop("CG_JOINT", None)
    if cache:
        env["CG_CACHE"] = cache
    else:
        env.pop("CG_CACHE", None)
    cmd = [binpath, "--ignored", "--nocapture", "--exact", "cg_probe", "--test-threads=1"]
    t0 = time.time()
    status = "ok"
    result_line = ""
    try:
        with open(log, "w") as lf:
            proc = subprocess.run(cmd, env=env, stdout=lf, stderr=subprocess.STDOUT, timeout=timeout)
        code = proc.returncode
    except subprocess.TimeoutExpired:
        code = -1
        status = "timeout"
    secs = time.time() - t0
    with open(log, errors="replace") as f:
        text = f.read()
    if status != "timeout":
        if code != 0 or "test result: ok" not in text:
            status = "failed"
        for line in text.splitlines():
            if line.startswith("RESULT "):
                result_line = line
    return (job, status, secs, f"{code}\t{result_line}")


def cmd_run(args):
    binpath = find_bin()
    out = os.environ.get("CG_OUT", "joint-or-not-out")
    cache = os.environ.get("CG_CACHE", os.path.join(out, "cache"))
    par = int(os.environ.get("CG_PAR", "4"))
    timeout = int(os.environ.get("CG_TIMEOUT", "900"))
    os.makedirs(os.path.join(out, "logs"), exist_ok=True)
    if cache:
        os.makedirs(cache, exist_ok=True)
    jobs = []
    for line in sys.stdin:
        line = line.rstrip("\n")
        if not line.strip() or line.startswith("#"):
            continue
        variant, frames, scene = line.split("\t")
        jobs.append((variant, int(frames), scene))
    print(f"# {len(jobs)} jobs, binary {binpath}, out {out}, cache {cache or 'off'}, par {par}, timeout {timeout}s", file=sys.stderr)
    status_path = os.path.join(out, "status.tsv")
    done = 0
    with open(status_path, "a") as statusf:
        with ThreadPoolExecutor(max_workers=par) as pool:
            for job, status, secs, extra in pool.map(lambda j: run_one(j, binpath, out, cache, timeout), jobs):
                variant, frames, scene = job
                statusf.write(f"{variant}\t{frames}\t{scene}\t{status}\t{secs:.1f}\t{extra}\n")
                statusf.flush()
                done += 1
                if done % 20 == 0 or status != "ok":
                    print(f"# {done}/{len(jobs)} {variant} {scene}: {status} ({secs:.0f}s)", file=sys.stderr)
    print(f"# done, status in {status_path}", file=sys.stderr)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    g = sub.add_parser("gen", help="emit the job list")
    g.add_argument("--scenes", help="file with frames<TAB>scene lines (default: the full matrix)")
    g.add_argument("--variants", help="comma list (default: a,b,c)")
    g.set_defaults(func=cmd_gen)
    r = sub.add_parser("run", help="run jobs from stdin")
    r.set_defaults(func=cmd_run)
    args = ap.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
