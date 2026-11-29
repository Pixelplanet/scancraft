#!/usr/bin/env python3
"""Per-site report of the marker-site features of a synth_eval run (open share, centre error, ring,
probe passes), for Reconstruct and Make Solid, and the same for two runs side by side.

    python3 -I marker_sites.py <eval dir> [<eval dir 2>] [--scenes=a,b,c] [--failing]  (--failing: only the sites that fail in the last dir)

Kinds counted as marker sites: `marker_site` (raw sticker) and `marker_hole` (Revo's Fused export).
A site "fails" when the eval's own checks fail it (`fails` not empty or probes missing); "open" is
`open_share` > 0.02 (the eval's limit), "off" is |centre_dev| > 0.05 mm.
"""
import json
import os
import statistics
import sys

DEFAULT = (
    "dome_r60_markers dome_r60_marker_holes dome_density_steps grazing_cylinder_r30 saddle_markers "
    "saddle_marker_holes ball_r15_markers ball_r15_marker_holes cylinder_r15_markers cylinder_r15_marker_holes "
    "cylinder_r65_markers cylinder_r65_marker_holes flat_markers flat_marker_holes plate_screws_bosses_ribs shell_two_pass"
).split()
KINDS = ("marker_site", "marker_hole")


def load(d, scene):
    try:
        return json.load(open(os.path.join(d, scene, "eval.json")))
    except OSError:
        return None


def sites(ev, mesh):
    for e in ev.get("evals", []):
        if e["mesh"] == mesh:
            return [f for f in e["features"] if f["kind"] in KINDS]
    return []


def row(f):
    m = f.get("metrics", {})
    return {
        "id": f["id"],
        "open": m.get("open_share"),
        "centre": m.get("centre_dev_mm"),
        "ring": m.get("ring_mm"),
        "rms": m.get("site_rms_mm"),
        "probes": f"{f['probes_passed']}/{f['probes']}",
        "ok": f["probes_passed"] == f["probes"] and not f.get("fails"),
    }


def fmt(x, d=3, sign=False):
    if x is None:
        return "-"
    return f"{x:+.{d}f}" if sign else f"{x:.{d}f}"


def summary(rows):
    n = len(rows)
    bad_open = [r for r in rows if (r["open"] or 0) > 0.02]
    off = [r for r in rows if r["centre"] is not None and abs(r["centre"]) > 0.05]
    ring = [r for r in rows if r["ring"] is not None and r["ring"] > 0.05]
    ok = [r for r in rows if r["ok"]]
    cen = [abs(r["centre"]) for r in rows if r["centre"] is not None]
    opn = [r["open"] for r in bad_open]
    return (
        f"{n} sites: {len(ok)} pass, {len(bad_open)} open (median open share "
        f"{fmt(statistics.median(opn) if opn else 0, 2)}, max {fmt(max(opn) if opn else 0, 2)}), "
        f"{len(off)} centre > 0.05, {len(ring)} ring > 0.05, median |centre| {fmt(statistics.median(cen) if cen else None)}"
    )


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    scenes = DEFAULT
    for a in sys.argv[1:]:
        if a.startswith("--scenes="):
            scenes = a.split("=", 1)[1].split(",")
    dirs = args
    only_failing = "--failing" in sys.argv
    for mesh in ("reconstruct", "solid"):
        print(f"\n=== {mesh} ===")
        totals = [[] for _ in dirs]
        for scene in scenes:
            lines = []
            for k, d in enumerate(dirs):
                ev = load(d, scene)
                rows = [row(f) for f in sites(ev, mesh)] if ev else []
                totals[k].extend(rows)
                lines.append(rows)
            if not any(lines):
                continue
            if only_failing and all(r["ok"] for r in lines[-1]):
                continue
            print(f"\n{scene}")
            ids = [r["id"] for r in max(lines, key=len)]
            head = "  site        " + "   ".join(f"[{os.path.basename(d.rstrip('/'))}] open  centre  ring  probes" for d in dirs)
            print(head)
            for sid in ids:
                if only_failing and next((r["ok"] for r in lines[-1] if r["id"] == sid), True):
                    continue
                cells = []
                for rows in lines:
                    r = next((r for r in rows if r["id"] == sid), None)
                    cells.append("-" if r is None else f"{fmt(r['open'], 2):>5} {fmt(r['centre'], 3, True):>7} {fmt(r['ring']):>6} {r['probes']:>5}{'' if r['ok'] else ' X'}")
                print(f"  {sid:<12}" + "  |  ".join(cells))
        print()
        for d, t in zip(dirs, totals):
            print(f"TOTAL [{os.path.basename(d.rstrip('/'))}] {summary(t)}")


main()
