#!/usr/bin/env python3
"""Compares two runs of the tracking benchmark (tools/eval/track.sh) and says better or worse.

  track_compare.py BASE NEW [--time-limit PCT]   what changed, worse first, then better
  track_compare.py --spread RUN1 RUN2 [RUN3 ...] change between runs with different seeds
  track_compare.py --self-test

BASE, NEW and RUN are result files or the folders track.sh wrote (track.json inside).
Exit 0: no limit crossed; 1: a limit crossed, or a case of BASE missing or failed in NEW;
2: unreadable or damaged file, or two runs that cannot be compared (mode, seed, noise or scene differ).
What the numbers mean: tools/eval/TRACKING.md.
"""
import json
import math
import os
import sys

# The limits of stable cases: at least 1.5 times what another seed does to them.
# metric: (label, absolute limit, relative limit, decimals, factor for printing, unit, higher is better)
# A change counts when it is larger than max(absolute, relative * BASE).
LIMITS = {
    "rot_worst_deg": ("worst rotation", 0.10, 0.15, 2, 1, "deg", False),
    "trans_worst_mm": ("worst position", 0.5, 0.15, 2, 1, "mm", False),
    "rot_median_deg": ("median rotation", 0.035, 0.10, 3, 1, "deg", False),
    "trans_median_mm": ("median position", 0.26, 0.10, 2, 1, "mm", False),
    "err_270_deg": ("error at 270 deg, rotation", 0.10, 0.15, 2, 1, "deg", False),
    "err_270_mm": ("error at 270 deg, position", 0.5, 0.15, 2, 1, "mm", False),
    "drift_deg_per_turn": ("drift per turn, rotation", 0.10, 0.15, 2, 1, "deg", False),
    "drift_mm_per_turn": ("drift per turn, position", 0.5, 0.15, 2, 1, "mm", False),
    "bad_frames": ("bad frames", 2, 0.10, 0, 1, "", False),
    "lost": ("lost frames", 2, 0.10, 0, 1, "", False),
    "lost_longest": ("longest loss", 2, 0.10, 0, 1, "frames", False),
    "tracked_share": ("tracked share", 0.01, 0, 1, 100, "%", True),
    "first_pose_frame": ("first pose", 3, 0, 0, 1, "frame", False),
    "wrong_pose_share": ("wrong-pose share", 0.005, 0, 2, 100, "%", False),
    "surface_median_mm": ("surface median", 0.02, 0.05, 3, 1, "mm", False),
    "surface_p95_mm": ("surface p95", 0.05, 0.08, 3, 1, "mm", False),
    "surface_over_1mm_share": ("surface over 1 mm", 0.005, 0.20, 2, 100, "%", False),
    "coverage": ("coverage", 0.012, 0, 1, 100, "%", True),
    "map_true": ("true map markers", 1.5, 0, 0, 1, "", True),
    "map_false": ("false map markers", 1, 0, 0, 1, "", False),
    # Some more table or turntable in the cloud is no fault. Background on this scale is: the pass
    # lost its crop and stores the room, which no other number shows while the poses are right.
    "scenery_share": ("background share", 0.10, 0, 1, 100, "%", False),
}

# Yes / no facts about the marker map a case was given: (label, the good value).
FLAGS = {
    "map_usable": ("captured map usable", True),
    "map_doubtful": ("captured map doubtful", False),
}

# Cases that another seed moves by more than the limits above allow, with limits of their own:
# 1.5 times the largest change between seeds 1 to 4 on 2026-12-22 (absolute; the relative limit
# still applies). Most Feature and Color passes jump because everything hangs on where the frames
# are missing: there a fifth seed can still cross a limit (see "The limits" in TRACKING.md). New
# values: `--spread`; report: docs/reports/2026-12-22-tracking-benchmark.md.
UNSTABLE = {
    "feature-hand-slow": {"rot_worst_deg": 2.5, "trans_worst_mm": 9.7, "wrong_pose_share": 0.0089,
        "surface_p95_mm": 0.084, "surface_over_1mm_share": 0.013},
    "feature-hand-normal": {"rot_worst_deg": 4.1, "trans_worst_mm": 18, "rot_median_deg": 0.072,
        "trans_median_mm": 0.32, "err_270_deg": 0.19, "err_270_mm": 0.83, "bad_frames": 3,
        "wrong_pose_share": 0.012, "surface_over_1mm_share": 0.0079},
    "feature-hand-fast": {"rot_worst_deg": 260, "trans_worst_mm": 740, "rot_median_deg": 270,
        "trans_median_mm": 780, "err_270_deg": 270, "err_270_mm": 780, "drift_deg_per_turn": 270,
        "drift_mm_per_turn": 2.4, "bad_frames": 120, "lost": 44, "lost_longest": 44, "tracked_share": 0.33,
        "wrong_pose_share": 1.2, "surface_median_mm": 0.17, "surface_p95_mm": 12,
        "surface_over_1mm_share": 0.27, "coverage": 0.32},
    "feature-table-slow": {"rot_worst_deg": 20, "trans_worst_mm": 94, "bad_frames": 47,
        "wrong_pose_share": 0.1, "surface_median_mm": 0.048, "surface_p95_mm": 1.3,
        "surface_over_1mm_share": 0.12, "coverage": 0.032},
    "feature-table-normal": {"rot_worst_deg": 28, "trans_worst_mm": 140, "rot_median_deg": 0.094,
        "trans_median_mm": 0.4, "bad_frames": 18, "lost": 220, "lost_longest": 220, "tracked_share": 1.2,
        "wrong_pose_share": 0.24, "surface_median_mm": 0.093, "surface_p95_mm": 5.7,
        "surface_over_1mm_share": 0.23, "coverage": 0.63, "scenery_share": 0.16},
    "feature-table-fast": {"rot_worst_deg": 34, "trans_worst_mm": 170, "rot_median_deg": 0.5,
        "trans_median_mm": 2.7, "err_270_deg": 0.74, "err_270_mm": 5.2, "bad_frames": 50, "lost": 120,
        "lost_longest": 120, "tracked_share": 1.2, "wrong_pose_share": 0.52, "surface_median_mm": 0.12,
        "surface_p95_mm": 8, "surface_over_1mm_share": 0.3, "coverage": 0.59, "scenery_share": 0.22},
    "feature-held": {"rot_worst_deg": 20, "trans_worst_mm": 84, "rot_median_deg": 9.6,
        "trans_median_mm": 38, "err_270_deg": 1.9, "drift_deg_per_turn": 7.6, "drift_mm_per_turn": 1.2,
        "bad_frames": 220, "lost": 200, "lost_longest": 200, "tracked_share": 1.1, "wrong_pose_share": 0.81,
        "surface_median_mm": 0.78, "surface_p95_mm": 8.1, "surface_over_1mm_share": 0.29, "coverage": 0.38,
        "scenery_share": 0.27},
    "feature-held-fast": {"rot_worst_deg": 53, "trans_worst_mm": 270, "rot_median_deg": 4.3,
        "trans_median_mm": 22, "err_270_deg": 0.22, "err_270_mm": 0.64, "bad_frames": 140, "lost": 240,
        "lost_longest": 240, "tracked_share": 1.3, "wrong_pose_share": 0.9, "surface_median_mm": 0.23,
        "surface_p95_mm": 6, "surface_over_1mm_share": 0.38, "coverage": 0.6, "scenery_share": 0.23},
    "feature-step": {"rot_worst_deg": 29, "trans_worst_mm": 140, "rot_median_deg": 0.21, "bad_frames": 26,
        "lost": 51, "lost_longest": 51, "tracked_share": 0.23, "wrong_pose_share": 0.24,
        "surface_median_mm": 0.047, "surface_p95_mm": 6, "surface_over_1mm_share": 0.15, "coverage": 0.18,
        "scenery_share": 0.16},
    "feature-uneven": {"rot_worst_deg": 23, "trans_worst_mm": 110, "rot_median_deg": 3.3,
        "trans_median_mm": 17, "bad_frames": 38, "lost": 260, "lost_longest": 260, "tracked_share": 1.4,
        "wrong_pose_share": 0.54, "surface_median_mm": 0.14, "surface_p95_mm": 5.2,
        "surface_over_1mm_share": 0.26, "coverage": 0.68, "scenery_share": 0.15},
    "feature-knock": {"rot_worst_deg": 260, "trans_worst_mm": 710, "rot_median_deg": 6.3,
        "trans_median_mm": 30, "err_270_deg": 180, "err_270_mm": 650, "drift_deg_per_turn": 270,
        "drift_mm_per_turn": 1.1, "bad_frames": 150, "lost": 150, "lost_longest": 150, "tracked_share": 0.6,
        "wrong_pose_share": 0.49, "surface_median_mm": 0.12, "surface_p95_mm": 34,
        "surface_over_1mm_share": 0.19, "coverage": 0.34},
    "feature-covered": {"wrong_pose_share": 0.048, "surface_over_1mm_share": 0.032, "coverage": 0.034},
    "marker-hand-normal": {"rot_worst_deg": 0.49, "trans_worst_mm": 3, "rot_median_deg": 0.36,
        "trans_median_mm": 1.4, "err_270_deg": 0.35, "err_270_mm": 1.8, "drift_deg_per_turn": 0.15,
        "bad_frames": 17, "wrong_pose_share": 0.069, "surface_median_mm": 0.2, "surface_p95_mm": 0.85,
        "surface_over_1mm_share": 0.18, "map_true": 4.5, "map_false": 4.5},
    "marker-hand-fast": {"trans_worst_mm": 1.1, "rot_median_deg": 0.18, "trans_median_mm": 0.73,
        "err_270_deg": 0.16, "err_270_mm": 0.59, "drift_deg_per_turn": 0.26, "surface_median_mm": 0.098,
        "surface_p95_mm": 0.35, "surface_over_1mm_share": 0.092, "map_false": 1.5},
    "marker-table-fast": {"rot_worst_deg": 11, "trans_worst_mm": 54, "rot_median_deg": 0.042,
        "surface_median_mm": 0.029, "surface_p95_mm": 0.053},
    "marker-held-13": {"rot_worst_deg": 1.2, "trans_worst_mm": 6.3, "rot_median_deg": 0.38,
        "trans_median_mm": 2.2, "err_270_deg": 0.38, "err_270_mm": 0.75, "drift_deg_per_turn": 0.21,
        "wrong_pose_share": 0.0084, "surface_median_mm": 0.27, "surface_p95_mm": 0.8,
        "surface_over_1mm_share": 0.045, "map_false": 3},
    "marker-table-26": {"rot_worst_deg": 0.29, "trans_worst_mm": 1.8, "rot_median_deg": 0.3,
        "trans_median_mm": 1.5, "err_270_deg": 0.34, "err_270_mm": 0.63, "drift_deg_per_turn": 0.22,
        "surface_median_mm": 0.2, "surface_p95_mm": 0.38, "map_false": 1.5},
    "marker-usb-table-normal": {"rot_median_deg": 0.07, "trans_median_mm": 0.4, "drift_deg_per_turn": 0.13,
        "surface_median_mm": 0.023, "surface_p95_mm": 0.068, "surface_over_1mm_share": 0.0073},
    "marker-auto-table-26": {"trans_worst_mm": 1.1, "rot_median_deg": 0.096, "trans_median_mm": 0.39,
        "err_270_deg": 0.29, "err_270_mm": 0.84, "surface_median_mm": 0.042, "surface_p95_mm": 0.11,
        "map_true": 3, "map_false": 3},
    "color-hand-normal": {"rot_worst_deg": 0.46, "trans_worst_mm": 2.2, "rot_median_deg": 0.11,
        "trans_median_mm": 0.46, "err_270_deg": 0.16, "err_270_mm": 0.78},
    "color-table-normal": {"rot_worst_deg": 30, "trans_worst_mm": 150, "rot_median_deg": 0.084,
        "trans_median_mm": 0.43, "bad_frames": 21, "lost": 220, "lost_longest": 220, "tracked_share": 1.2,
        "wrong_pose_share": 0.27, "surface_median_mm": 0.14, "surface_p95_mm": 8.3,
        "surface_over_1mm_share": 0.28, "coverage": 0.63, "scenery_share": 0.22},
    "color-table-fast": {"rot_worst_deg": 28, "trans_worst_mm": 140, "rot_median_deg": 0.17,
        "trans_median_mm": 0.93, "err_270_deg": 0.59, "err_270_mm": 2.9, "bad_frames": 50, "lost": 120,
        "lost_longest": 120, "tracked_share": 1.2, "wrong_pose_share": 0.54, "surface_median_mm": 0.12,
        "surface_p95_mm": 6.5, "surface_over_1mm_share": 0.26, "coverage": 0.59, "scenery_share": 0.21},
    "color-held": {"rot_worst_deg": 18, "trans_worst_mm": 78, "rot_median_deg": 12, "trans_median_mm": 52,
        "err_270_deg": 2.2, "drift_deg_per_turn": 2, "bad_frames": 210, "lost": 200, "lost_longest": 200,
        "tracked_share": 1.1, "wrong_pose_share": 0.79, "surface_median_mm": 1.3, "surface_p95_mm": 6.4,
        "surface_over_1mm_share": 0.39, "coverage": 0.21, "scenery_share": 0.27},
    "color-step": {"rot_worst_deg": 29, "trans_worst_mm": 140, "rot_median_deg": 0.26,
        "trans_median_mm": 1.2, "bad_frames": 17, "lost": 51, "lost_longest": 51, "tracked_share": 0.23,
        "wrong_pose_share": 0.18, "surface_median_mm": 0.043, "surface_p95_mm": 5.6,
        "surface_over_1mm_share": 0.14, "coverage": 0.19, "scenery_share": 0.2},
    "color-uneven": {"rot_worst_deg": 27, "trans_worst_mm": 130, "rot_median_deg": 3.4,
        "trans_median_mm": 17, "bad_frames": 41, "lost": 260, "lost_longest": 260, "tracked_share": 1.4,
        "wrong_pose_share": 0.58, "surface_median_mm": 0.17, "surface_p95_mm": 6.5,
        "surface_over_1mm_share": 0.27, "coverage": 0.68, "scenery_share": 0.16},
    "color-vase": {"rot_worst_deg": 150, "trans_worst_mm": 650, "rot_median_deg": 18, "trans_median_mm": 90,
        "err_270_deg": 38, "err_270_mm": 190, "drift_deg_per_turn": 38, "drift_mm_per_turn": 2.3,
        "bad_frames": 260, "lost": 240, "lost_longest": 240, "tracked_share": 1.3, "wrong_pose_share": 1.5,
        "surface_median_mm": 1.6, "surface_p95_mm": 4.7, "surface_over_1mm_share": 0.86, "coverage": 0.67,
        "scenery_share": 1.2},
    "color-table-26": {"rot_worst_deg": 3.8, "trans_worst_mm": 18, "rot_median_deg": 0.049,
        "bad_frames": 4.5, "lost": 27, "lost_longest": 27, "tracked_share": 0.11, "wrong_pose_share": 0.19,
        "surface_median_mm": 0.12, "surface_p95_mm": 9.6, "surface_over_1mm_share": 0.19, "coverage": 0.084,
        "scenery_share": 0.13},
    "standin-hand-normal": {"rot_worst_deg": 44, "trans_worst_mm": 190, "rot_median_deg": 0.36,
        "trans_median_mm": 1.3, "err_270_deg": 0.35, "err_270_mm": 1.8, "drift_deg_per_turn": 0.13,
        "bad_frames": 27, "lost": 21, "lost_longest": 21, "tracked_share": 0.085, "wrong_pose_share": 0.12,
        "surface_median_mm": 0.18, "surface_p95_mm": 1.2, "surface_over_1mm_share": 0.16, "coverage": 0.07,
        "map_true": 4.5, "map_false": 4.5},
}

# Numbers that exist only if the pass got far enough round, in cases where the noise seed alone decides
# whether it does (seeds 1 to 4): there a number that comes or goes is listed, but is no verdict.
# In every other case a number that becomes null counts as worse. New values: `--spread`.
AT_270 = ("err_270_deg", "err_270_mm")
DRIFT = ("drift_deg_per_turn", "drift_mm_per_turn")
COMES_AND_GOES = {
    "feature-table-normal": AT_270 + DRIFT,
    "feature-table-fast": AT_270 + DRIFT,
    "feature-held": AT_270 + DRIFT,
    "feature-held-fast": AT_270 + DRIFT,
    "feature-uneven": AT_270 + DRIFT,
    "feature-knock": AT_270,
    "color-table-normal": AT_270 + DRIFT,
    "color-table-fast": AT_270 + DRIFT,
    "color-held": AT_270 + DRIFT,
    "color-uneven": AT_270 + DRIFT,
    "color-vase": AT_270 + DRIFT,
}

TIMES = ("time_ms_median", "time_ms_p95", "fusion_wait_ms")
# What must be equal for two runs to be comparable.
SAME = ("format", "mode", "seed", "noise", "lost_patience", "lost_stride")


class Unusable(Exception):
    """Exit 2."""


def check_shape(run):
    """Raises unless everything the comparison reads is there and of the right kind."""
    run["mode"], run["seed"], run["noise"]
    for facts in run["motions"].values():
        facts["scene_hash"]
    for case in run["cases"]:
        case["motion"]
        if not isinstance(case["name"], str):
            raise TypeError("a case without a name")
        if case["error"]:
            continue
        for metric in tuple(LIMITS) + TIMES:
            value = case["metrics"].get(metric)
            if value is not None and (isinstance(value, bool) or not math.isfinite(value)):
                raise ValueError("%s of %s is %r" % (metric, case["name"], value))
        for flag in FLAGS:
            if case.get(flag) not in (None, True, False):
                raise ValueError("%s of %s is %r" % (flag, case["name"], case[flag]))


def load(path):
    if os.path.isdir(path):
        path = os.path.join(path, "track.json")
    try:
        with open(path, encoding="utf-8") as f:
            run = json.load(f)
        check_shape(run)
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as e:
        raise Unusable("cannot read %s: %s %s" % (path, type(e).__name__, e))
    return run


def check_comparable(base, new, seed=True):
    for key in SAME:
        if (seed or key != "seed") and base.get(key) != new.get(key):
            raise Unusable("the runs do not match: %s is %s and %s" % (key, base.get(key), new.get(key)))
    for motion, facts in base["motions"].items():
        other = new["motions"].get(motion)
        if other and other["scene_hash"] != facts["scene_hash"]:
            raise Unusable("the simulated scene '%s' differs between the runs (scene_hash): a changed "
                           "simulator must not be read as a changed tracker" % motion)


def limit_for(case, metric, base, limits=None):
    _, absolute, relative = (limits or LIMITS)[metric][:3]
    absolute = UNSTABLE.get(case, {}).get(metric, absolute)
    return max(absolute, relative * abs(base))


def cell(metric, value):
    if value is None:
        return "none"
    _, _, _, digits, factor, unit, _ = LIMITS[metric]
    return ("%.*f %s" % (digits, value * factor, unit)).strip()


def came_or_went(case, metric, a, b):
    """A number that is there in only one of the runs, where another seed does the same."""
    return (a is None) != (b is None) and metric in COMES_AND_GOES.get(case, ())


def judge(case, metric, a, b):
    """(+1 worse, -1 better, 0 within the limit; size of the change in limits)."""
    if a is None and b is None or came_or_went(case, metric, a, b):
        return 0, 0.0
    if b is None:
        return 1, math.inf
    if a is None:
        return -1, math.inf
    change = a - b if LIMITS[metric][6] else b - a
    limit = limit_for(case, metric, a)
    # (0.30 - 0.20 is a hair more than 0.10 in floating point.)
    if abs(change) <= limit * (1 + 1e-9) + 1e-12:
        return 0, abs(change) / limit
    return (1 if change > 0 else -1), abs(change) / limit


def describe(run):
    parts = ["commit %s%s" % (str(run.get("commit"))[:10], " + local changes" if run.get("dirty") else ""),
             "%s set" % run["mode"], "seed %s" % run["seed"], "%s jobs on %s cores" % (run.get("jobs"), run.get("cores"))]
    parts += ["%s %s" % (key, run[key]) for key in ("tune", "fault") if run.get(key)]
    return ", ".join(parts)


def table(title, rows):
    print("\n### %s\n" % title)
    if not rows:
        print("Nothing.")
        return
    print("| Case | Metric | Base | New | Change / limit |")
    print("| --- | --- | --- | --- | --- |")
    for size, case, metric, a, b in sorted(rows, key=lambda r: (-r[0], r[1], r[2])):
        if metric in FLAGS:
            words = {None: "none", True: "yes", False: "no"}
            print("| %s | %s | %s | %s | - |" % (case, FLAGS[metric][0], words[a], words[b]))
            continue
        note = " (own limit)" if metric in UNSTABLE.get(case, {}) else ""
        print("| %s | %s | %s | %s | %s%s |" % (case, LIMITS[metric][0], cell(metric, a), cell(metric, b),
                                            "-" if math.isinf(size) else "%.1f x" % size, note))


def compare(base, new, time_limit=None):
    check_comparable(base, new)
    print("Base: %s\nNew:  %s" % (describe(base), describe(new)))
    old = {c["name"]: c for c in base["cases"]}
    now = {c["name"]: c for c in new["cases"]}
    worse, better, problems, slow, came_went = [], [], [], [], []
    identical = 0
    for name, a in old.items():
        b = now.get(name)
        if b is None:
            problems.append("`%s` is missing in the new run" % name)
            continue
        if b["error"]:
            if not a["error"]:
                problems.append("`%s` gives no result any more: %s" % (name, b["error"]))
            continue
        if a["error"]:
            print("\n`%s` gives a result again (base: %s)" % (name, a["error"]))
            continue
        same = True
        for metric in LIMITS:
            x, y = a["metrics"].get(metric), b["metrics"].get(metric)
            same = same and x == y
            if came_or_went(name, metric, x, y):
                came_went.append("`%s`: %s %s -> %s" % (name, LIMITS[metric][0], cell(metric, x), cell(metric, y)))
            verdict, size = judge(name, metric, x, y)
            if verdict:
                (worse if verdict > 0 else better).append((size, name, metric, x, y))
        for flag, (_, good) in FLAGS.items():
            x, y = a.get(flag), b.get(flag)
            same = same and x == y
            if x != y:
                (better if y is good else worse).append((math.inf, name, flag, x, y))
        identical += same
        for metric in TIMES[:1]:
            x, y = a["metrics"].get(metric), b["metrics"].get(metric)
            if time_limit is not None and x and y and y > x * (1 + time_limit / 100.0):
                slow.append("`%s`: %.0f -> %.0f ms per frame" % (name, x, y))
    table("Worse", worse)
    table("Better", better)
    if came_went:
        print("\n### Came or went (no verdict: in these cases another seed does the same)\n\n" + "\n".join("- " + c for c in came_went))
    print("\n%s have exactly the same quality numbers." % ("All %d cases" % len(old) if identical == len(old) else "%d of %d cases" % (identical, len(old))))
    extra = [n for n in now if n not in old]
    if extra:
        print("\nOnly in the new run: %s" % ", ".join(extra))
    times(old, now, base, new)
    if problems:
        print("\n### Missing\n\n" + "\n".join("- " + p for p in problems))
    if slow:
        print("\n### Slower than the limit of %g %%\n\n" % time_limit + "\n".join("- " + s for s in slow))
    failed = bool(worse or problems or slow)
    print("\nResult: %s" % ("WORSE (%d limits crossed, %d cases missing)" % (len(worse) + len(slow), len(problems)) if failed else "no limit crossed"))
    return 1 if failed else 0


def times(old, now, base, new):
    both = [n for n in old if n in now and old[n]["metrics"].get("time_ms_median") and now[n]["metrics"].get("time_ms_median")]
    if not both:
        return
    ratios = sorted(now[n]["metrics"]["time_ms_median"] / old[n]["metrics"]["time_ms_median"] for n in both)
    fair = base.get("jobs") == new.get("jobs") == 1 and base.get("cores") == new.get("cores")
    print("\nTime per frame, new / base: median %.2f, from %.2f to %.2f over the cases%s." % (
        ratios[len(ratios) // 2], ratios[0], ratios[-1], "" if fair else " (not comparable: that needs --jobs 1 on the same kind of machine)"))


def spread(runs):
    """Largest change of each metric between any two seeds."""
    for r in runs[1:]:
        check_comparable(runs[0], r, seed=False)
    seeds = [r["seed"] for r in runs]
    if len(set(seeds)) != len(seeds):
        raise Unusable("--spread needs runs with different seeds, got %s" % seeds)
    print("Seeds %s, commit %s\n" % (seeds, str(runs[0].get("commit"))[:10]))
    by_name = [{c["name"]: c["metrics"] for c in r["cases"] if not c["error"]} for r in runs]
    names = [n for n in by_name[0] if all(n in b for b in by_name)]
    over = {}
    print("| Metric | Largest change | in case | Second | in case | Limit there | Cases over 2/3 of the limit |")
    print("| --- | --- | --- | --- | --- | --- | --- |")
    for metric in LIMITS:
        rows = []
        for n in names:
            v = [b[n].get(metric) for b in by_name]
            if any(x is None for x in v):
                if not all(x is None for x in v) and metric not in COMES_AND_GOES.get(n, ()):
                    over.setdefault(n, []).append("%s %s" % (LIMITS[metric][0], " / ".join(cell(metric, x) for x in v)))
                continue
            change = max(v) - min(v)
            limit = limit_for(n, metric, min(v))
            rows.append((change, n, limit))
            # Limits must be at least 1.5 times what a new seed does.
            if change * 1.5 > limit:
                over.setdefault(n, []).append("%s %s" % (LIMITS[metric][0], " / ".join(cell(metric, x) for x in v)))
        rows.sort(key=lambda r: (-r[0], r[1]))
        if not rows:
            continue
        rows.append((0.0, "-", 0.0))
        count = sum(1 for c, _, l in rows if c * 1.5 > l)
        print("| %s | %s | %s | %s | %s | %s | %d |" % (LIMITS[metric][0], cell(metric, rows[0][0]), rows[0][1], cell(metric, rows[1][0]), rows[1][1], cell(metric, rows[0][2]), count))
    print("\nCases where a new seed moves a metric by more than 2/3 of its limit, or makes it come and go without "
          "being listed in COMES_AND_GOES (values per seed):\n")
    for n, metrics in sorted(over.items(), key=lambda kv: -len(kv[1])):
        print("- `%s`: %s" % (n, "; ".join(metrics)))
    if not over:
        print("None.")
    return 0


# ----------------------------------------------------------------------------------- self-test

def self_test():
    import contextlib
    import copy
    import io
    import tempfile

    metrics = {m: 1.0 for m in LIMITS}
    metrics.update(rot_worst_deg=0.2, tracked_share=0.9, coverage=0.9, bad_frames=4, time_ms_median=50.0, drift_deg_per_turn=None)
    metrics.update(map_true=15, map_false=0, scenery_share=0.0)
    base = {"format": 2, "mode": "full", "seed": 1, "noise": {"depth_sigma_mm": 0.25}, "lost_patience": 30, "lost_stride": 5,
            "motions": {"m": {"scene_hash": "a"}},
            "cases": [{"name": n, "motion": "m", "error": None, "map_usable": True, "map_doubtful": False, "metrics": dict(metrics)}
                      for n in ("feature-table-normal", "two")]}

    def changed(**values):
        run = copy.deepcopy(base)
        run["cases"][1]["metrics"].update(values)
        return run

    def changed_case(**values):
        return edited(lambda r: r["cases"][1].update(values))

    def edited(edit):
        run = copy.deepcopy(base)
        edit(run)
        return run

    tests = [
        ("equal runs", base, 0),
        ("just inside the limit", changed(rot_worst_deg=0.2999), 0),
        ("just outside the limit", changed(rot_worst_deg=0.3001), 1),
        ("much better", changed(rot_worst_deg=0.01), 0),
        ("coverage falls", changed(coverage=0.85), 1),
        ("coverage rises", changed(coverage=0.95), 0),
        ("tracked share falls", changed(tracked_share=0.88), 1),
        ("a number becomes null", changed(rot_worst_deg=None), 1),
        ("null becomes a number", changed(drift_deg_per_turn=5.0), 0),
        ("only times change", changed(time_ms_median=500.0, time_ms_p95=9.0), 0),
        ("another commit, tune and fault", edited(lambda r: r.update(commit="x", tune="anchor", fault="coarse-fit")), 0),
        ("background fused", changed(scenery_share=0.64), 1),
        ("a little more table", changed(scenery_share=0.05), 0),
        ("true map markers lost", changed(map_true=8), 1),
        ("one true map marker less", changed(map_true=14), 0),
        ("map not usable any more", edited(lambda r: r["cases"][1].update(map_usable=False)), 1),
        ("map doubtful", edited(lambda r: r["cases"][1].update(map_doubtful=True)), 1),
        ("error at 270 deg gone, stable case", changed(err_270_deg=None), 1),
        ("the same where a seed does it", edited(lambda r: r["cases"][0]["metrics"].update(err_270_deg=None)), 0),
        ("worst rotation gone in that case", edited(lambda r: r["cases"][0]["metrics"].update(rot_worst_deg=None)), 1),
        ("missing case", edited(lambda r: r["cases"].pop()), 1),
        ("failed case", edited(lambda r: r["cases"][0].update(error="boom", metrics={})), 1),
        ("extra case", edited(lambda r: r["cases"].append(dict(r["cases"][0], name="three"))), 0),
        ("another seed", edited(lambda r: r.update(seed=2)), 2),
        ("another mode", edited(lambda r: r.update(mode="quick")), 2),
        ("another noise", edited(lambda r: r["noise"].update(depth_sigma_mm=0.1)), 2),
        ("another scene", edited(lambda r: r["motions"]["m"].update(scene_hash="b")), 2),
        ("broken file", "{ not json", 2),
        ("not a result file", {"cases": 3}, 2),
        ("a list instead of an object", [], 2),
        ("metrics are null", changed_case(metrics=None), 2),
        ("a metric is text", changed(coverage="0.9"), 2),
        ("a metric is NaN", changed(coverage=math.nan), 2),
        ("motions are null", edited(lambda r: r.update(motions=None)), 2),
        ("lost frames fed differently", edited(lambda r: r.update(lost_stride=1)), 2),
    ]
    failed = 0
    with tempfile.TemporaryDirectory() as folder:
        def write(name, content):
            path = os.path.join(folder, name)
            with open(path, "w", encoding="utf-8") as f:
                f.write(content if isinstance(content, str) else json.dumps(content))
            return path

        def check(name, args, want):
            nonlocal failed
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                got = main(args)
            failed += got != want
            print("%-36s exit %d %s" % (name, got, "ok" if got == want else "WRONG, expected %d" % want))

        a = write("base.json", base)
        for name, new, want in tests:
            check(name, [a, write("new.json", new)], want)
        slower = write("new.json", changed(time_ms_median=80.0))
        check("times with --time-limit 50", [a, slower, "--time-limit", "50"], 1)
        check("times with --time-limit 70", [a, slower, "--time-limit", "70"], 0)
        check("missing file", [a, os.path.join(folder, "none.json")], 2)
        check("--spread, other seed", ["--spread", a, write("s2.json", edited(lambda r: r.update(seed=2)))], 0)
        check("--spread, same seed", ["--spread", a, a], 2)
    print("self-test: %s" % ("%d wrong" % failed if failed else "all right"))
    return 1 if failed else 0


def main(args):
    args = list(args)
    try:
        if args == ["--self-test"]:
            return self_test()
        if args[:1] in (["-h"], ["--help"]):
            print(__doc__.strip())
            return 0
        if args[:1] == ["--spread"] and len(args) >= 3:
            return spread([load(p) for p in args[1:]])
        time_limit = None
        if "--time-limit" in args:
            i = args.index("--time-limit")
            try:
                time_limit = float(args[i + 1])
            except (IndexError, ValueError):
                raise Unusable("--time-limit needs a number of percent")
            del args[i:i + 2]
        if len(args) != 2 or any(a.startswith("-") for a in args):
            raise Unusable("usage: track_compare.py BASE NEW [--time-limit PCT] | --spread RUN1 RUN2 ... | --self-test")
        return compare(load(args[0]), load(args[1]), time_limit)
    except Unusable as e:
        print("track_compare.py: %s" % e, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
