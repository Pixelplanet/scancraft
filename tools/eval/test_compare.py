"""Tests of `compare.py`'s options and of the numbers `summary.py` copies.

    python test_compare.py

Only the standard library.
"""

import copy
import io
import json
import os
import sys
import tempfile
import unittest
from contextlib import redirect_stdout

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.dont_write_bytecode = True

import compare  # noqa: E402
import summary  # noqa: E402

MESH = {
    "components": 1, "genus": 4, "watertight": True, "boundary_loops": 3, "probes_passed": 20, "probes": 22,
    "failed_features": ["M1"], "rms_mm": 0.05, "p99_mm": 0.2, "missing_share": 0.002, "truth_to_out_p99_mm": 0.3,
    "outer_p50_mm": -0.01, "outer_abs_p50_mm": 0.03, "lost_share": 0.004, "open_hole_area_mm2": 100.0,
}
BASE = {
    "commit": "a", "mode": "full",
    "scenes": {name: {"points": 1000, "truth_genus": 4, "error": None, "reconstruct": dict(MESH), "solid": dict(MESH)} for name in ("relief_fine", "flat_vents", "flat_laser_strays")},
    "isolation": {"lowest": {"share": 97.0, "pass": "x"}, "passes": {"relief_fine pass 1": {"kept_share": 99.0}}},
    "plane_cut": {"verdict": {"ok": 18, "all": 18}, "passes": {}},
}


class Compare(unittest.TestCase):
    def run_compare(self, change, *options):
        """compare.py on BASE and a changed copy: (exit code, output)."""
        other = copy.deepcopy(BASE)
        change(other)
        with tempfile.TemporaryDirectory() as d:
            paths = []
            for name, s in (("a", BASE), ("b", other)):
                paths.append(os.path.join(d, name + ".json"))
                with open(paths[-1], "w", encoding="utf-8") as f:
                    json.dump(s, f)
            argv, sys.argv = sys.argv, ["compare.py", *options, *paths]
            out = io.StringIO()
            try:
                with redirect_stdout(out):
                    code = compare.main()
            finally:
                sys.argv = argv
        return code, out.getvalue()

    def set(self, key, value, mesh="solid", scene="relief_fine"):
        def change(s):
            s["scenes"][scene][mesh][key] = value
        return change

    def test_without_options_every_difference_is_listed(self):
        self.assertEqual(self.run_compare(lambda s: None)[0], 0)
        code, out = self.run_compare(self.set("lost_share", 0.001))
        self.assertEqual(code, 1)
        self.assertIn("1 of", out)
        self.assertIn("lost_share", out)

    def test_worse_knows_the_direction(self):
        for key, better, worse in (
            ("lost_share", 0.001, 0.006), ("rms_mm", 0.03, 0.06), ("probes_passed", 21, 19), ("components", 0, 2),
            ("open_hole_area_mm2", 50.0, 102.0), ("failed_features", [], ["M1", "M2"]), ("genus", 4, 5), ("outer_p50_mm", 0.005, 0.02),
        ):
            with self.subTest(key=key):
                code, out = self.run_compare(self.set(key, better), "--worse")
                self.assertEqual(code, 0, out)
                code, out = self.run_compare(self.set(key, worse), "--worse")
                self.assertEqual(code, 1, out)
                self.assertIn("relief_fine 1 worse", out)
        self.assertEqual(self.run_compare(self.set("watertight", False), "--worse")[0], 1)

    def test_genus_is_judged_by_the_true_one(self):
        def both(genus):
            def change(s):
                s["scenes"]["relief_fine"]["truth_genus"] = 4
                s["scenes"]["relief_fine"]["solid"]["genus"] = genus
            return change
        base = BASE["scenes"]["relief_fine"]["solid"]
        old, base["genus"] = base["genus"], 7
        try:
            self.assertEqual(self.run_compare(both(5), "--worse")[0], 0)
            self.assertEqual(self.run_compare(both(1), "--worse")[0], 0)
            self.assertEqual(self.run_compare(both(0), "--worse")[0], 1)
        finally:
            base["genus"] = old

    def test_worse_has_a_tolerance(self):
        for key, inside in (("rms_mm", 0.054), ("lost_share", 0.0049), ("open_hole_area_mm2", 100.9)):
            self.assertEqual(self.run_compare(self.set(key, inside), "--worse")[0], 0, key)

    def test_a_number_without_a_known_direction_counts_as_worse(self):
        def change(s):
            s["scenes"]["flat_vents"]["solid"]["brand_new"] = 2
        code, out = self.run_compare(change, "--worse")
        self.assertEqual(code, 1, out)
        old = BASE["scenes"]["flat_vents"]["solid"]
        old["brand_new"] = 1
        try:
            code, out = self.run_compare(change, "--worse")
        finally:
            del old["brand_new"]
        self.assertEqual(code, 1, out)
        self.assertIn("no known direction", out)

    def test_groups_are_named_when_clean(self):
        code, out = self.run_compare(lambda s: None, "--worse")
        self.assertEqual(code, 0)
        self.assertIn("relief: relief_fine clean, shell_two_pass not in both runs", out)
        self.assertIn("strays: flat_laser_strays clean", out)
        self.assertIn("holes: flat_vents clean", out)

    def test_common_leaves_out_new_keys_and_aggregates_but_nothing_else(self):
        def newer(s):
            s["scenes"]["own_laser_plate"] = copy.deepcopy(s["scenes"]["flat_vents"])
            s["scenes"]["flat_vents"]["solid"]["brand_new"] = 2
            s["isolation"]["lowest"] = {"share": 12.0, "pass": "own"}
            s["plane_cut"]["verdict"] = {"ok": 19, "all": 20}
        self.assertEqual(self.run_compare(newer)[0], 1)
        code, out = self.run_compare(newer, "--common")
        self.assertEqual(code, 0, out)
        self.assertEqual(self.run_compare(newer, "--common", "--worse")[0], 0)

        def moved(s):
            newer(s)
            s["isolation"]["passes"]["relief_fine pass 1"]["kept_share"] = 98.0
        code, out = self.run_compare(moved, "--common")
        self.assertEqual(code, 1)
        self.assertIn("kept_share", out)

    def test_a_mesh_that_was_not_built_is_worse_whatever_the_options(self):
        def failed(s):
            s["scenes"]["relief_fine"]["solid"] = None
        for options in ((), ("--common",), ("--worse",), ("--common", "--worse")):
            with self.subTest(options=options):
                code, out = self.run_compare(failed, *options)
                self.assertEqual(code, 1, out)
                self.assertIn("| `scenes.relief_fine.solid` | <built> | <not built> |", out)
                self.assertNotIn("relief_fine.solid.genus", out)
        self.assertIn("relief_fine 1 worse", out)

    def test_a_mesh_that_is_built_now_is_a_difference_but_not_worse(self):
        base = BASE["scenes"]["relief_fine"]
        mesh, base["solid"] = base["solid"], None

        def built(s):
            s["scenes"]["relief_fine"]["solid"] = dict(MESH)
        try:
            self.assertEqual(self.run_compare(built, "--common", "--worse")[0], 0)
            code, out = self.run_compare(built, "--common")
            self.assertEqual(code, 1)
            self.assertIn("| <not built> | <built> |", out)
            # Not built in either run: nothing to report.
            self.assertEqual(self.run_compare(lambda s: None, "--worse")[0], 0)
        finally:
            base["solid"] = mesh

    def test_an_unknown_option_is_refused(self):
        self.assertEqual(self.run_compare(lambda s: None, "--wrose")[0], 2)


class Summary(unittest.TestCase):
    def test_the_outer_numbers_are_copied_and_old_runs_have_none(self):
        mesh = {"mesh": "solid", "outer": {"lost_share": 0.01234, "data_abs_p50_mm": None}, "topology": {}, "global": {}}
        entry = summary.scene_entry({"scene": "x", "evals": [mesh], "settings": {"cell_mm": 0.35}})
        self.assertEqual(entry["solid"]["lost_share"], 0.01234)
        self.assertEqual(entry["settings"]["cell_mm"], 0.35)
        del mesh["outer"]
        old = summary.scene_entry({"scene": "x", "evals": [mesh]})
        self.assertNotIn("lost_share", old["solid"])
        self.assertNotIn("settings", old)


if __name__ == "__main__":
    unittest.main()
