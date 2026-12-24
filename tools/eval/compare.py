"""Compares `tools/eval/run.sh` summaries: what changed between evaluation passes.

    python compare.py [--common] [--worse] A B [C]

Takes the `summary.json` files (or the run folders holding them) of two or three runs and prints a
markdown table of every number that differs, per scene and metric. Timings are left out: they
differ between runs even on the same commit (`*.seconds`, `*_seconds`, `*_s`, `total_s`, memory),
and so are the run parameters (`jobs`, `mode`, `utc`, the commit).

Ends with one line on what is identical. Exit code 0 when nothing but timings differs, 1 when
something does, 2 when a summary cannot be read.

`--common` compares only what every run has: keys missing in one of them are left out (a run of an
older commit has no number that was added later, nor the newer scenes), and so are the aggregates
over all scenes, which one new scene can move (`isolation.lowest`, the tools' verdict counts). The
per-scene and per-pass numbers behind those are compared. A mesh (or any other record) one run has and
the other tried but did not get (`null` in its summary) is no missing key: it is listed as one row,
"not built" where the later run lacks it, and counts as worse there.

`--worse` lists only what got worse from A to the last run, by a direction per metric and with a
tolerance (0.005 mm for lengths, 0.001 for shares, 1 % for areas, none for counts). A number
without a known direction that differs counts as worse. Then it names the relief, stray and hole
scenes, also when they are clean. Exit code 1 when anything is listed.

Runs with `python3` or `python` (Git Bash on Windows). Only the standard library.
"""

import json
import os
import re
import sys

# Values that say how a run was made, or how long it took, rather than what it measured: not
# comparable between runs (times especially: a --jobs 4 run is not as fast per scene as --jobs 1).
NOT_COMPARED = ("jobs", "mode", "utc", "commit", "branch", "dirty", "cargo_target_dir", "synth_data")


# Over all scenes: a scene more or less changes them.
AGGREGATES = ("isolation.lowest", "plane_cut.verdict", "align_consistency.verdict")

# `--worse`: which way is worse, by the last part of the key. The tolerance is in the key's unit;
# areas have a relative one.
LENGTH_MM = 0.005
SHARE = 0.001
AREA = 0.01
HIGHER_IS_WORSE = {
    "rms_mm": LENGTH_MM, "p99_mm": LENGTH_MM, "truth_to_out_p99_mm": LENGTH_MM,
    "outer_abs_p50_mm": LENGTH_MM, "outer_abs_p95_mm": LENGTH_MM, "data_abs_p50_mm": LENGTH_MM,
    "std_mm": LENGTH_MM, "p5_p95_mm": LENGTH_MM,
    "rotation_error_deg": LENGTH_MM, "displacement_mm": LENGTH_MM, "rmse_mm": LENGTH_MM,
    "missing_share": SHARE, "outer_no_mesh_share": SHARE, "lost_share": SHARE, "lost_share_any": SHARE,
    "inner_layer_share": SHARE, "visibility_conflict": SHARE, "piercing": SHARE,
    "components": 0, "boundary_loops": 0, "table_kept": 0, "clutter_pieces": 0,
    "self_intersections_after": 0, "folded_edges_after": 0,
}
RELATIVE_HIGHER_IS_WORSE = {"open_hole_area_mm2": AREA, "invented_area_mm2": AREA, "invented_near_data_mm2": AREA}
LOWER_IS_WORSE = {"probes_passed": 0, "part_kept": 0, "watertight": 0, "manifold": 0, "placed": 0, "kept_share": SHARE, "overlap": SHARE, "all_same": 0}
# Further from 0 is worse.
SIGNED = {"outer_p50_mm": LENGTH_MM, "wall_offset_mm": LENGTH_MM}
# How big something is or how it was run, neither better nor worse.
NEUTRAL = ("points", "probes", "outer_samples", "triangles", "mesh_triangles", "saved_triangles")

# Named by `--worse` whether they are clean or not.
GROUPS = (
    ("relief", ("relief_fine", "shell_two_pass", "shell_three_pass", "shell_on_rim")),
    ("strays", ("flat_laser_strays", "shell_two_pass", "shell_three_pass")),
    ("holes", ("flat_vents", "flat_vents_same_side", "perforated_grille", "perforated_grille_same_side", "heldout_faces_a", "heldout_faces_b", "plate_screws_bosses_ribs")),
)


def is_number(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def why_worse(key, a, b, truth_genus=None):
    """Why going from `a` to `b` is worse for `key`, or None. `truth_genus`: the scene's."""
    if same(a, b):
        return None
    last = key.rsplit(".", 1)[-1]
    if last in NEUTRAL:
        return None
    if last == "failed_features":
        # The list also shows which ones; what counts is every feature that failed in b only.
        new = sorted(set(b or []) - set(a or [])) if isinstance(a, list) and isinstance(b, list) else [b]
        return "newly failed: %s" % ", ".join(map(str, new)) if new else None
    if NOT_BUILT in (a, b):
        return "not built" if b == NOT_BUILT else None
    if a == "<missing>" or b == "<missing>":
        return "only in one run"
    if last == "genus" and is_number(a) and is_number(b) and is_number(truth_genus):
        return "genus further from the true %d" % truth_genus if abs(b - truth_genus) > abs(a - truth_genus) else None
    if isinstance(a, bool) and isinstance(b, bool) and last in LOWER_IS_WORSE:
        return "no longer true" if a else None
    if is_number(a) and is_number(b):
        if last in HIGHER_IS_WORSE:
            return "higher" if b - a > HIGHER_IS_WORSE[last] + 1e-9 else None
        if last in RELATIVE_HIGHER_IS_WORSE:
            return "higher" if b - a > RELATIVE_HIGHER_IS_WORSE[last] * abs(a) + 1e-9 else None
        if last in LOWER_IS_WORSE:
            return "lower" if a - b > LOWER_IS_WORSE[last] + 1e-9 else None
        if last in SIGNED:
            return "further from 0" if abs(b) - abs(a) > SIGNED[last] + 1e-9 else None
    return "changed (no known direction)"


def scene_of(key):
    """The scene a key belongs to, or None (run-level and real-scan numbers)."""
    m = re.match(r"(?:scenes|align_consistency\.scenes)\.([^.]+)\.", key) or re.match(r"(?:plane_cut|isolation)\.passes\.(\S+) pass ", key)
    return m.group(1) if m else None


def worse_rows(a, b, keys):
    """(key, a, b, why) of every key that got worse."""
    rows = []
    for k in keys:
        x, y = a.get(k, "<missing>"), b.get(k, "<missing>")
        m = re.match(r"scenes\.([^.]+)\.", k)
        why = why_worse(k, x, y, a.get("scenes.%s.truth_genus" % m.group(1)) if m else None)
        if why:
            rows.append((k, x, y, why))
    return rows


def print_groups(rows, scenes):
    print("\nGroups:")
    for name, members in GROUPS:
        parts = []
        for scene in members:
            n = sum(1 for r in rows if scene_of(r[0]) == scene)
            parts.append("%s %s" % (scene, "not in both runs" if scene not in scenes else "%d worse" % n if n else "clean"))
        print("- %s: %s" % (name, ", ".join(parts)))


def is_not_comparable(key):
    last = key.rsplit(".", 1)[-1].lower()
    if last in NOT_COMPARED:
        return True
    return last in ("seconds", "total_seconds", "total_s", "wall_seconds") \
        or last.endswith("_seconds") or last.endswith("_s") or last.endswith("_mb")


NOT_BUILT = "<not built>"
BUILT = "<built>"


def lost_records(flat):
    """Records some run has numbers under while another has only `null` at their name: a mesh that
    failed. {name: [BUILT or NOT_BUILT or "<missing>" per run]}."""
    under = [{k[:m.start()] for k in f for m in re.finditer(r"[.\[]", k)} for f in flat]
    out = {}
    for f in flat:
        for k, v in f.items():
            if v is None and k not in out and any(k in u for u in under):
                out[k] = [BUILT if k in u else NOT_BUILT if k in g else "<missing>" for g, u in zip(flat, under)]
    return out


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
    options = [a for a in sys.argv[1:] if a.startswith("--")]
    paths = [a for a in sys.argv[1:] if not a.startswith("--")]
    common, worse = "--common" in options, "--worse" in options
    if len(paths) < 2 or len(paths) > 3 or set(options) - {"--common", "--worse"}:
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

    # A mesh one run did not build stands for all of its numbers, which that run cannot have.
    lost = lost_records(flat)
    for k, states in lost.items():
        for f, state in zip(flat, states):
            for inner in [i for i in f if i.startswith((k + ".", k + "["))]:
                del f[inner]
            f[k] = state

    keys = sorted(set().union(*[set(f) for f in flat]))
    compared = [k for k in keys if not is_not_comparable(k)]
    timings = len(keys) - len(compared)
    if common:
        every = len(compared)
        compared = [k for k in compared if all(k in f for f in flat) and not any(k == g or k.startswith(g + ".") for g in AGGREGATES)]
        skipped = every - len(compared)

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
    if common:
        print("Only numbers every run has are compared: %d keys left out.\n" % skipped)
    if worse:
        bad = worse_rows(flat[0], flat[-1], compared)
        if bad:
            print("| metric | run A | run %s | worse because |" % chr(64 + len(runs)))
            print("| --- | --- | --- | --- |")
            for k, x, y, why in bad:
                print("| `%s` | %s | %s | %s |" % (k, fmt(x), fmt(y), why))
            print()
        print("%d of %d compared numbers got worse (%d differ)." % (len(bad), len(compared), len(rows)))
        print_groups(bad, set.intersection(*[set(s.get("scenes") or {}) for _, s in runs]))
        return 1 if bad else 0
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
