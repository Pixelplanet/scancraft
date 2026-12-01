"""Compares `tools/eval/run.sh` summaries: what changed between evaluation passes.

    python compare.py A [B [C]]

Takes the `summary.json` files (or the run folders holding them) of two or three runs and prints a
markdown table of every number that differs, per scene and metric. Timings are left out: they
differ between runs even on the same commit (`*.seconds`, `*_seconds`, `*_s`, `total_s`, memory),
and so are the run parameters (`jobs`, `mode`, `utc`, the commit).

Ends with one line on what is identical. Exit code 0 when nothing but timings differs, 1 when
something does, 2 when a summary cannot be read.

Runs with `python3` or `python` (Git Bash on Windows). Only the standard library.
"""

import json
import os
import sys

# Values that say how a run was made, or how long it took, rather than what it measured: not
# comparable between runs (times especially: a --jobs 4 run is not as fast per scene as --jobs 1).
NOT_COMPARED = ("jobs", "mode", "utc", "commit", "branch", "dirty", "cargo_target_dir", "synth_data")


def is_not_comparable(key):
    last = key.rsplit(".", 1)[-1].lower()
    if last in NOT_COMPARED:
        return True
    return last in ("seconds", "total_seconds", "total_s", "wall_seconds") \
        or last.endswith("_seconds") or last.endswith("_s") or last.endswith("_mb")


def load(path):
    if os.path.isdir(path):
        path = os.path.join(path, "summary.json")
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def flatten(value, prefix, out):
    if isinstance(value, dict):
        for k in value:
            flatten(value[k], "%s.%s" % (prefix, k) if prefix else str(k), out)
    elif isinstance(value, list):
        # A list of scalars is one value; a list of records is flattened by index so a changed
        # entry shows up by scene/pass rather than as one big blob.
        if all(not isinstance(v, (dict, list)) for v in value):
            out[prefix] = value
        else:
            for i, v in enumerate(value):
                flatten(v, "%s[%d]" % (prefix, i), out)
    else:
        out[prefix] = value


def fmt(v):
    if isinstance(v, bool) or v is None:
        return str(v).lower() if isinstance(v, bool) else "-"
    if isinstance(v, float):
        return ("%.4f" % v).rstrip("0").rstrip(".")
    if isinstance(v, list):
        return json.dumps(v, separators=(",", ":"))
    return str(v)


def same(a, b):
    if isinstance(a, float) or isinstance(b, float):
        if isinstance(a, bool) or isinstance(b, bool):
            return a is b
        try:
            return abs(float(a) - float(b)) < 1e-9
        except (TypeError, ValueError):
            return a == b
    return a == b


def main():
    paths = sys.argv[1:]
    if len(paths) < 2 or len(paths) > 3:
        print(__doc__)
        return 2
    runs = []
    for p in paths:
        try:
            runs.append((p, load(p)))
        except (OSError, ValueError) as e:
            print("cannot read %s: %s" % (p, e), file=sys.stderr)
            return 2
    flat = []
    for _, s in runs:
        f = {}
        flatten(s, "", f)
        flat.append(f)

    keys = sorted(set().union(*[set(f) for f in flat]))
    compared = [k for k in keys if not is_not_comparable(k)]
    timings = len(keys) - len(compared)

    header = "| metric | " + " | ".join("run %s" % (chr(65 + i)) for i in range(len(runs))) + " |"
    rows = []
    for k in compared:
        vals = [f.get(k, "<missing>") for f in flat]
        if all(same(vals[0], v) for v in vals[1:]):
            continue
        rows.append("| `%s` | %s |" % (k, " | ".join(fmt(v) for v in vals)))

    print("# Evaluation comparison\n")
    for i, (p, s) in enumerate(runs):
        print("- run %s: `%s` — commit %s, branch %s, %s, jobs %s%s" % (
            chr(65 + i), p, s.get("commit") or "?", s.get("branch") or "?", s.get("mode") or "?",
            s.get("jobs") or "1", " (dirty)" if str(s.get("dirty", "")).lower() == "true" else ""))
    print()
    if rows:
        print(header)
        print("|" + " --- |" * (len(runs) + 1))
        print("\n".join(rows))
        print()
        print("%d of %d compared numbers differ (%d timing/run values are not compared)." % (len(rows), len(compared), timings))
    else:
        print("No compared number differs (%d numbers compared; %d timing/memory values are not compared)." % (len(compared), timings))
    return 0 if not rows else 1


if __name__ == "__main__":
    sys.exit(main())
