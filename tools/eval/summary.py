"""Builds `tools/eval/run.sh`'s compact summary from the tools' outputs.

    python summary.py write DIR
        Reads the tool outputs in DIR (see tools/eval/run.sh) and writes DIR/summary.json.
    python summary.py scenes INDEX
        Prints the scenes with more than one pass, comma-separated (`--quick`'s scene list).

Runs with `python3` or `python` (Git Bash on Windows). Only the standard library.
"""

import json
import os
import re
import sys


def load_json(path):
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError) as e:
        return {"__error__": str(e)}


def num(v, nd=4):
    """Rounds a number for the summary (so a comparison of runs does not see last-digit noise)."""
    if isinstance(v, bool) or v is None:
        return v
    if isinstance(v, (int, float)):
        return round(float(v), nd)
    return v


# ---------------------------------------------------------------------------- commit.txt

def read_meta(d):
    meta = {}
    path = os.path.join(d, "commit.txt")
    try:
        with open(path, encoding="utf-8") as f:
            for line in f:
                if "=" in line:
                    k, v = line.rstrip("\n").split("=", 1)
                    meta[k.strip()] = v
    except OSError:
        pass
    return meta


# ---------------------------------------------------------------------------- synth_eval

# The outer-surface numbers of a mesh (`eval.rs`, `Outer`).
OUTER = ("outer_samples", "outer_p50_mm", "outer_abs_p50_mm", "outer_abs_p95_mm", "outer_no_mesh_share",
         "lost_share", "lost_share_any", "inner_layer_share", "invented_area_mm2", "invented_near_data_mm2",
         "open_hole_area_mm2", "data_abs_p50_mm")


def scene_entry(r):
    by_mesh = {m.get("mesh"): m for m in r.get("evals") or []}
    entry = {
        "points": sum(p.get("points") or 0 for p in r.get("passes") or []),
        "truth_genus": (r.get("truth_topology") or {}).get("genus"),
        "error": r.get("error"),
    }
    for mesh in ("reconstruct", "solid"):
        m = by_mesh.get(mesh)
        if m is None:
            entry[mesh] = None
            continue
        topo = m.get("topology") or {}
        glob = m.get("global") or {}
        out = glob.get("out_to_truth") or {}
        truth = glob.get("truth_to_out") or {}
        entry[mesh] = {
            "components": topo.get("components"),
            "genus": topo.get("genus"),
            "watertight": topo.get("watertight"),
            "boundary_loops": topo.get("boundary_loops"),
            "probes_passed": m.get("probes_passed"),
            "probes": m.get("probes"),
            "failed_features": sorted(f.get("id") for f in m.get("features") or [] if f.get("fails")),
            "rms_mm": num(out.get("rms_mm")),
            "p99_mm": num(out.get("p99_mm")),
            "missing_share": num(glob.get("missing_share")),
            "truth_to_out_p99_mm": num(truth.get("p99_mm")),
        }
        # Missing in runs of commits before 2026-12-22.
        outer = m.get("outer") or {}
        entry[mesh].update({k: num(outer[k], 5) for k in OUTER if k in outer})
    noise = r.get("noise") or {}
    if noise:
        clouds = [("pass_%d" % (i + 1), p) for i, p in enumerate(noise.get("passes") or [])]
        clouds += [(k, noise.get(k) or {}) for k in ("merged", "prepared")]
        entry["noise"] = {k: {"std_mm": num(p.get("std_mm")), "p5_p95_mm": num(p.get("p5_p95_mm"))} for k, p in clouds}
    if r.get("settings"):
        entry["settings"] = r["settings"]
    return entry


def synth_section(d):
    path = os.path.join(d, "synth_eval", "results.json")
    data = load_json(path)
    if isinstance(data, dict):
        return {"__error__": data.get("__error__", "results.json is not a list")}
    out = {}
    for r in data:
        name = r.get("scene")
        if name:
            out[name] = scene_entry(r)
    return out


# ---------------------------------------------------------------------------- plane cut

def plane_cut_section(d):
    out = {}
    data = load_json(os.path.join(d, "plane_cut", "results.json"))
    if isinstance(data, dict):
        out["__error__"] = data.get("__error__", "results.json is not a list")
        data = []
    passes = {}
    for row in data:
        after = row.get("after") or []
        if not after:
            continue
        main = next((a for a in after if abs((a.get("margin_mm") or 0) - 0.5) < 1e-3), after[0])
        o = main.get("outcome") or {}
        key = "%s pass %s" % (row.get("scene"), row.get("pass"))
        # Every margin the tool ran (0.3 / 0.5 / 1.0 mm): part kept, table left, clutter joined
        # (`clutter_pieces`: kept pieces that are mostly table or clutter). The margin's name is
        # its value, so a run with other margins shows up as new keys.
        margins = {}
        for entry in after:
            om = entry.get("outcome") or {}
            margins["%g" % (entry.get("margin_mm") or 0)] = {
                "part_kept": om.get("part_kept"),
                "part_above_margin": om.get("part_above_margin"),
                "part_total": om.get("part_total"),
                "table_kept": om.get("table_kept"),
                "clutter_pieces": om.get("clutter_pieces"),
                "pieces": om.get("pieces"),
                "choice": om.get("choice"),
                "source": entry.get("source"),
                "fit_offset_mm": num(entry.get("fit_offset_mm")),
                "fit_angle_deg": num(entry.get("fit_angle_deg")),
            }
        passes[key] = {
            "margins": margins,
            "has_table": row.get("has_table"),
            "checked": row.get("checked"),
            "margin_mm": main.get("margin_mm"),
            "part_kept": o.get("part_kept"),
            "part_above_margin": o.get("part_above_margin"),
            "part_in_margin": o.get("part_in_margin"),
            "part_total": o.get("part_total"),
            "table_total": o.get("table_total"),
            "table_kept": o.get("table_kept"),
            "strays_kept": o.get("strays_kept"),
            "pieces": o.get("pieces"),
            "clutter_pieces": o.get("clutter_pieces"),
            "choice": o.get("choice"),
            "fallback": o.get("fallback"),
            "source": main.get("source"),
            "fit_offset_mm": num(main.get("fit_offset_mm")),
            "fit_angle_deg": num(main.get("fit_angle_deg")),
            "sure": num(main.get("sure"), 2),
            "before_a": {k: (row.get("before_a") or {}).get(k) for k in ("part_kept", "table_kept", "choice", "fallback")},
        }
    out["passes"] = passes
    # run.sh keeps the tool's text at the top of the run folder; also read the tool's own file.
    text = os.path.join(d, "plane_cut.txt")
    if not os.path.exists(text):
        text = os.path.join(d, "plane_cut", "results.txt")
    out["verdict"] = verdict_counts(text)
    return out


def verdict_counts(path):
    """`ok` and `all` from the tool's own verdict summary (the tool decides what passes)."""
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            lines = f.read().splitlines()
    except OSError:
        return None
    for line in reversed(lines):
        m = re.match(r"\s+(\d+) of (\d+) passes pass\s*$", line)
        if m:
            return {"ok": int(m.group(1)), "all": int(m.group(2))}
    return None


# ---------------------------------------------------------------------------- alignment

def align_section(d):
    """`synth_align_consistency`'s results: per scene and pair the direction check, per pass the
    pose against the truth (`<out>/align_consistency/results.json`)."""
    path = os.path.join(d, "align_consistency", "results.json")
    if not os.path.exists(path):
        return None
    data = load_json(path)
    if isinstance(data, dict):
        return {"__error__": data.get("__error__", "results.json is not a list")}
    scenes = {}
    for r in data:
        name = r.get("scene")
        if not name:
            continue
        scenes[name] = {
            "passes": [
                {
                    "pass": p.get("pass"),
                    "name": p.get("name"),
                    "placed": p.get("placed"),
                    "rotation_error_deg": num(p.get("rotation_error_deg")),
                    "displacement_mm": num(p.get("displacement_mm")),
                    "ambiguous": p.get("ambiguous"),
                }
                for p in r.get("passes") or []
            ],
            "edges": [
                {
                    "from": e.get("from_name"),
                    "to": e.get("to_name"),
                    "state": e.get("state"),
                    "accepted": e.get("accepted"),
                    "consistency": e.get("consistency"),
                    "agreement_deg": num(e.get("agreement_deg")),
                    "agreement_mm": num(e.get("agreement_mm")),
                    "reverse_check_deg": num(e.get("reverse_check_deg")),
                    "reverse_check_mm": num(e.get("reverse_check_mm")),
                    "ambiguity_ratio": num(e.get("ambiguity_ratio")),
                }
                for e in r.get("edges") or []
            ],
            "verdict": r.get("verdict"),
        }
    out = {"scenes": scenes}
    text = os.path.join(d, "align_consistency.txt")
    if not os.path.exists(text):
        text = os.path.join(d, "align_consistency", "results.txt")
    out["verdict"] = align_verdict_counts(text)
    return out


def align_verdict_counts(path):
    """`ok`, `all` and `failed` from the tool's verdict line (it decides what passes)."""
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            lines = f.read().splitlines()
    except OSError:
        return None
    for line in reversed(lines):
        m = re.match(r"\s*Verdict \(tagged scenes\): (\d+) of (\d+) pass, (\d+) failed\s*$", line)
        if m:
            return {"ok": int(m.group(1)), "all": int(m.group(2)), "failed": int(m.group(3))}
    return None


# ---------------------------------------------------------------------------- isolation

def isolation_section(d):
    """The per-pass table of `synth_isolation` (`<out>/isolation.txt`)."""
    try:
        with open(os.path.join(d, "isolation", "isolation.txt"), encoding="utf-8", errors="replace") as f:
            text = f.read()
    except OSError:
        return None
    passes = {}
    lowest = None
    for line in text.splitlines():
        m = re.match(r"Lowest part-only kept share: ([-\d.]+) % \((.*)\)\s*$", line)
        if m:
            lowest = {"share": float(m.group(1)), "pass": m.group(2)}
            continue
        if line.count("|") != 2:
            continue
        try:
            left, mid, right = [s.strip() for s in line.split("|")]
            lt, mt, rt = left.split(), mid.split(), right.split()
            kept = float(lt[3].rstrip("%"))
            entry = {
                "part": int(lt[2]),
                "kept_share": kept,
                "unsure": " ".join(lt[4:]) or None,
                "support": int(mt[0]),
                "below": int(mt[1]),
                "other": int(mt[2]),
                "pieces": mt[3],
                "raw_part": rt[0],
                "raw_table": rt[1],
                "raw_kept_share": float(rt[2].rstrip("%")),
                "raw_unsure": " ".join(rt[3:]) or None,
            }
        except (IndexError, ValueError):
            continue
        passes["%s pass %s" % (lt[0], lt[1])] = entry
    return {"passes": passes, "lowest": lowest}


# ---------------------------------------------------------------------------- real scans

def real_section(d):
    app = load_json(os.path.join(d, "real", "app_report.json"))
    solid = load_json(os.path.join(d, "real", "solid_report.json"))
    if isinstance(app, dict) and "__error__" in app and "__error__" in solid:
        return None
    app = app if isinstance(app, dict) and "__error__" not in app else {}
    solid = solid if isinstance(solid, dict) and "__error__" not in solid else {}

    def g(dct, *keys):
        for k in keys:
            dct = (dct or {}).get(k)
        return dct

    summary = app.get("solid") or {}
    topo = solid.get("topology") or {}
    reconstruct = app.get("reconstruct") or {}
    reopened = app.get("reopened") or {}

    def shifts(v):
        if not isinstance(v, dict):
            return v
        return {k: num(x) for k, x in v.items()}

    def pairs(v):
        if not isinstance(v, list):
            return v
        keep = ("a", "b", "samples_before", "mean_before_mm", "rms_before_mm", "worst_cell_before_mm",
                "samples_after", "mean_after_mm", "rms_after_mm", "worst_cell_after_mm")
        return [{k: num(p.get(k)) for k in keep if k in p} for p in v]

    def corrections(v):
        if not isinstance(v, list):
            return v
        keep = ("scan", "rotation_deg", "bias_mm", "samples", "rms_before_mm", "rms_after_mm", "observed")
        return [{k: num(c.get(k)) for k in keep if k in c} for c in v]

    out = {
        "solid": {
            "genus": summary.get("genus", topo.get("genus_total")),
            "components": summary.get("components", topo.get("components")),
            "watertight": summary.get("watertight", topo.get("watertight")),
            "manifold": summary.get("manifold", topo.get("manifold")),
            "triangles": summary.get("triangles", topo.get("triangles")),
            "wall_median_mm": num(summary.get("wall_median_mm", solid.get("wall_median_mm")), 3),
            "holes_filled": summary.get("holes_filled", solid.get("holes_filled")),
            "marker_sites": summary.get("marker_sites"),
            "sites_faired": summary.get("sites_faired"),
            "self_intersections_before": solid.get("self_intersections_before"),
            "folded_edges_before": solid.get("folded_edges_before"),
            "self_intersections_after": solid.get("self_intersections_after"),
            "folded_edges_after": solid.get("folded_edges_after"),
            # Present from the solid-tilt work on; null on commits that do not report them.
            "scan_shifts": shifts(solid.get("scan_shifts_mm")),
            "scan_corrections": corrections(solid.get("scan_corrections")),
            "scan_pairs": pairs(solid.get("scan_pairs")),
            "anchor_scan": solid.get("anchor_scan"),
            "scan_skips": solid.get("scan_skips"),
            "solid_seconds": num(summary.get("solid_seconds"), 2),
        },
        "align": {
            "refine": g(app, "align", "refine"),
            "placements": [
                {
                    "pass": p.get("pass"),
                    "placed": p.get("placed"),
                    "verdict": p.get("verdict"),
                    "overlap": num(p.get("overlap")),
                    "rmse_mm": num(p.get("rmse_mm")),
                    "visibility_conflict": num(p.get("visibility_conflict")),
                    "wall_offset_mm": num(p.get("wall_offset_mm")),
                    "piercing": num(p.get("piercing")),
                }
                for p in g(app, "align", "placements") or []
            ],
            "edges": g(app, "align", "edges") or [],
        },
        "reconstruct": {"triangles": reconstruct.get("triangles"), "seconds": num(reconstruct.get("seconds"), 2)},
        "reopened": {
            "mesh_triangles": g(reopened, "mesh_triangles"),
            "saved_triangles": g(reopened, "saved_triangles"),
            "all_same": all(p.get("same") and p.get("pose_same") for p in reopened.get("passes") or []) if reopened else None,
        },
        "app_total_seconds": num(app.get("total_seconds"), 2),
    }
    return out


# ---------------------------------------------------------------------------- write

def write(d):
    meta = read_meta(d)
    tools = {}
    for key, field in (("synth_eval", "synth_eval_seconds"), ("plane_cut", "plane_cut_seconds"),
                       ("isolation", "isolation_seconds"), ("real_solid", "real_solid_seconds"),
                       ("real_align", "real_align_seconds")):
        if field in meta:
            tools[key] = {"wall_seconds": num(meta[field], 1)}
    summary = {
        "commit": meta.get("commit"),
        "branch": meta.get("branch"),
        "dirty": meta.get("dirty"),
        "utc": meta.get("utc"),
        "mode": meta.get("mode"),
        "jobs": int(meta["jobs"]) if meta.get("jobs", "").isdigit() else meta.get("jobs"),
        "tools": tools,
        "total_seconds": num(meta.get("total_seconds"), 1),
        "scenes": synth_section(d),
        "plane_cut": plane_cut_section(d),
        "align_consistency": align_section(d),
        "isolation": isolation_section(d),
        "real": real_section(d),
    }
    with open(os.path.join(d, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=1, sort_keys=True)
        f.write("\n")
    return summary


def multi_scenes(index_path):
    data = load_json(index_path)
    if not isinstance(data, dict):
        return ""
    names = []
    for s in data.get("scenes") or []:
        name = s.get("scene") or s.get("name")
        if name and len(s.get("passes") or []) > 1:
            names.append(name)
    return ",".join(names)


def main():
    args = sys.argv[1:]
    if not args or args[0] in ("-h", "--help"):
        print(__doc__)
        return 2
    if args[0] == "scenes" and len(args) >= 2:
        print(multi_scenes(args[1]))
        return 0
    if args[0] == "write" and len(args) >= 2:
        s = write(args[1])
        print("summary: %d scenes, %d plane cut passes, %d alignment scenes, %d isolation passes, real: %s"
              % (len(s["scenes"]), len((s["plane_cut"] or {}).get("passes") or {}),
                 len((s["align_consistency"] or {}).get("scenes") or {}),
                 len((s["isolation"] or {}).get("passes") or {}), "yes" if s["real"] else "no"))
        return 0
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main())
