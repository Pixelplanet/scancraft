"""Compares two `synth_eval` runs field by field, ignoring times and the job count.

    python same_results.py A/results.json B/results.json

Used to prove that `--jobs 1` and `--jobs auto` measure the same things: every field must be
equal except the times (`seconds`, `peak_mb`, …) and the recorded job count (`jobs`). Prints the
first 40 differences by path; exit code 0 when there are none, 1 when there are.

Runs with `python3` or `python` (Git Bash on Windows). Only the standard library.
"""

import json
import sys

IGNORED = ("jobs", "peak_mb", "wall_seconds")


def ignored(key):
    k = key.lower()
    return k in IGNORED or "seconds" in k or k.endswith("_s") or k.endswith("_mb")


def walk(a, b, path, diffs):
    if isinstance(a, dict) and isinstance(b, dict):
        for k in sorted(set(a) | set(b)):
            if ignored(k):
                continue
            if k not in a or k not in b:
                diffs.append("%s.%s: only in %s" % (path, k, "A" if k in a else "B"))
            else:
                walk(a[k], b[k], "%s.%s" % (path, k), diffs)
    elif isinstance(a, list) and isinstance(b, list):
        # A stage list is [(stage, seconds)]: compare the stage names, not the times.
        if path.rsplit(".", 1)[-1] == "stages" and all(isinstance(x, list) and len(x) == 2 for x in a + b):
            if [x[0] for x in a] != [x[0] for x in b]:
                diffs.append("%s: stages %r vs %r" % (path, [x[0] for x in a], [x[0] for x in b]))
            return
        if len(a) != len(b):
            diffs.append("%s: %d vs %d entries" % (path, len(a), len(b)))
        for i in range(min(len(a), len(b))):
            walk(a[i], b[i], "%s[%d]" % (path, i), diffs)
    elif a != b:
        diffs.append("%s: %r vs %r" % (path, a, b))


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    try:
        a = json.load(open(sys.argv[1], encoding="utf-8"))
        b = json.load(open(sys.argv[2], encoding="utf-8"))
    except (OSError, ValueError) as e:
        print("cannot read: %s" % e, file=sys.stderr)
        return 2
    diffs = []
    walk(a, b, "", diffs)
    if not diffs:
        print("identical except times and the job count")
        return 0
    for d in diffs[:40]:
        print(d)
    if len(diffs) > 40:
        print("... %d more" % (len(diffs) - 40))
    print("%d differences" % len(diffs))
    return 1


if __name__ == "__main__":
    sys.exit(main())
