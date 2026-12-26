#!/usr/bin/env python3
"""Tests of tools/test/plan.py (the planning behind tools/test/run.sh).

    python3 tools/test/test_plan.py

Only the standard library; builds fixture repos in temporary directories, so it needs
no cargo build and no network. Run it after changing plan.py, run.sh's planning or the
map format; run.sh runs it automatically when tools/test itself changed.
"""

import os
import shutil
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.dont_write_bytecode = True

import plan  # noqa: E402


def w(root, rel, text):
    """Write a fixture file (LF), creating parent dirs."""
    path = os.path.join(root, rel)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    return path


class Fixture(object):
    """A tiny workspace: packages with lib targets, programs with tests, source files."""

    def __init__(self, root):
        self.root = root
        self.packages = {}
        self.programs = {}

    def package(self, name, deps=(), subdir="crates"):
        d = os.path.join(self.root, subdir, name)
        os.makedirs(d, exist_ok=True)
        manifest = os.path.join(d, "Cargo.toml")
        if not os.path.isfile(manifest):
            w(self.root, os.path.join(subdir, name, "Cargo.toml"), "[package]\nname=\"%s\"\n" % name)
        pkg = plan.Package(name, manifest, [], set(deps))
        self.packages[name] = pkg
        return pkg

    def lib(self, pkg_name, target_name, root_file, tests):
        """tests: dict name -> status. root_file repo-relative."""
        pkg = self.packages[pkg_name]
        src = os.path.join(self.root, root_file)
        pkg.targets.append(plan.Target(target_name, ["lib"], src, True))
        prog = plan.Program(pkg_name, target_name, "lib", root_file,
                            os.path.dirname(root_file))
        prog.tests = dict(tests)
        self.programs[(pkg_name, target_name)] = prog
        return prog

    def repo(self):
        return plan.Repo(self.root, self.packages, self.programs)


class MapParsing(unittest.TestCase):
    def test_program_and_test_lines(self):
        text = ("# comment\r\n"
                "PROGRAM\tp1\tt1\tlib\tsrc/lib.rs\t.\r\n"
                "TEST\tp1\tt1\tfoo::bar\tsrc/foo.rs\t1.5\r\n"
                "TEST\tp1\tt1\tbaz\tsrc/lib.rs\tignored\r\n")
        programs, order = plan.parse_map(text)
        self.assertEqual(order, [("p1", "t1")])
        prog = programs[("p1", "t1")]
        self.assertEqual(prog.kind, "lib")
        self.assertEqual(prog.tests["foo::bar"], "1.5")
        self.assertEqual(prog.tests["baz"], "ignored")
        self.assertEqual(prog.test_files["foo::bar"], "src/foo.rs")

    def test_status_seconds(self):
        self.assertEqual(plan.status_seconds("1.5"), 1.5)
        self.assertEqual(plan.status_seconds("FAILED:2.5"), 2.5)
        self.assertIsNone(plan.status_seconds("ignored"))
        self.assertIsNone(plan.status_seconds("unknown"))
        self.assertIsNone(plan.status_seconds("abc"))


class ClassifyFile(unittest.TestCase):
    def test_documents(self):
        self.assertEqual(plan.classify_file("docs/STATUS.md")[0], "doc")
        self.assertEqual(plan.classify_file("crates/x/README.md")[0], "doc")
        self.assertEqual(plan.classify_file("docs/a/b/c.txt")[0], "doc")

    def test_shared_means_full(self):
        self.assertEqual(plan.classify_file("Cargo.toml")[0], "full")
        self.assertEqual(plan.classify_file("Cargo.lock")[0], "full")
        self.assertEqual(plan.classify_file("crates/x/Cargo.toml")[0], "full")
        self.assertEqual(plan.classify_file("apps/scancraft/build.rs")[0], "full")
        self.assertEqual(plan.classify_file("crates/scancraft-core/src/lib.rs")[0], "full")
        self.assertEqual(plan.classify_file(".github/workflows/windows.yml")[0], "full")

    def test_crate_and_app(self):
        self.assertEqual(plan.classify_file("crates/scancraft-laser/src/lib.rs")[0], "crate")
        self.assertEqual(plan.classify_file("crates/scancraft-laser/tests/t.rs")[0], "crate")
        self.assertEqual(plan.classify_file("crates/scancraft-laser/examples/e.rs")[0], "crateWhole")
        self.assertEqual(plan.classify_file("apps/scancraft/src/model.rs")[0], "app")
        self.assertEqual(plan.classify_file("tools/test/plan.py")[0], "script")

    def test_unknown_means_full(self):
        self.assertEqual(plan.classify_file("tools/eval/run.sh")[0], "full")
        self.assertEqual(plan.classify_file("packaging/x.ps1")[0], "full")
        self.assertEqual(plan.classify_file("random.txt")[0], "full")


class ModuleTree(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="plan-test-")
        self.addCleanup(shutil.rmtree, self.dir, True)

    def test_mod_path_include_and_inline(self):
        w(self.dir, "src/lib.rs", """
mod foo;
#[path = "bar.rs"]
mod baz;
mod tests {
    #[test]
    fn inline_test() {}
    mod deep {
        include!("deep_tests.rs");
    }
}
""")
        w(self.dir, "src/foo.rs", """
#[test]
fn foo_test() {}
""")
        w(self.dir, "src/bar.rs", """
#[test]
fn bar_test() {}
""")
        w(self.dir, "src/deep_tests.rs", """
#[test]
fn deep_test() {}
""")
        p = plan.CrateParse(self.dir, "pkg", "src/lib.rs")
        self.assertIn("foo", p.modules)
        self.assertIn("baz", p.modules)
        self.assertIn("tests", p.modules)
        self.assertIn("tests::deep", p.modules)
        # tests attributed with their full module path, include! attributed to its file
        all_tests = {}
        for frel, info in p.files.items():
            for name in info.tests:
                all_tests[name] = frel
        self.assertEqual(all_tests.get("foo::foo_test"), "src/foo.rs")
        self.assertEqual(all_tests.get("baz::bar_test"), "src/bar.rs")
        self.assertEqual(all_tests.get("tests::inline_test"), "src/lib.rs")
        self.assertEqual(all_tests.get("tests::deep::deep_test"), "src/deep_tests.rs")

    def test_crlf_file(self):
        path = os.path.join(self.dir, "src")
        os.makedirs(path, exist_ok=True)
        with open(os.path.join(path, "lib.rs"), "w", newline="") as f:
            f.write("mod foo;\r\n#[test]\r\nfn a() {}\r\n")
        with open(os.path.join(path, "foo.rs"), "w", newline="") as f:
            f.write("#[test]\r\nfn b() {}\r\n")
        p = plan.CrateParse(self.dir, "pkg", "src/lib.rs")
        names = set()
        for info in p.files.values():
            names |= set(info.tests)
        self.assertIn("a", names)
        self.assertIn("foo::b", names)

    def test_ignored_attribute(self):
        w(self.dir, "src/lib.rs", """
#[test]
#[ignore = "needs data"]
fn needs_data() {}
#[test]
fn plain() {}
""")
        p = plan.CrateParse(self.dir, "pkg", "src/lib.rs")
        info = p.files["src/lib.rs"]
        self.assertTrue(info.tests["needs_data"]["ignored"])
        self.assertFalse(info.tests["plain"]["ignored"])


class References(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="plan-test-")
        self.addCleanup(shutil.rmtree, self.dir, True)

    def test_reference_kinds(self):
        w(self.dir, "src/lib.rs", "mod a;\nmod b;\n")
        w(self.dir, "src/a.rs", """
use crate::b::Thing;
use super::b;
use scancraft_other::thing::Stuff;
fn f() { crate::b::helper(); }
""")
        w(self.dir, "src/b.rs", "pub struct Thing;\npub fn helper() {}\n")
        p = plan.CrateParse(self.dir, "pkg", "src/lib.rs")
        refs = p.files["src/a.rs"].refs
        self.assertIn(("pkg", "b"), refs)
        self.assertIn(("pkg", "b::Thing"), refs)
        self.assertIn(("scancraft_other", "thing::Stuff"), refs)
        # a mod declaration alone is not a behavioural edge ...
        self.assertEqual(p.files["src/lib.rs"].children, set())
        self.assertEqual(p.files["src/a.rs"].children, set())
        # ... but a bare usage of the declared child module is
        w(self.dir, "src/lib.rs", "mod a;\nmod b;\nfn f() { b::helper(); }\n")
        p2 = plan.CrateParse(self.dir, "pkg", "src/lib.rs")
        self.assertIn(("pkg", "b"), p2.files["src/lib.rs"].refs)


class RepoGraph(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="plan-test-")
        self.addCleanup(shutil.rmtree, self.dir, True)
        self.fx = Fixture(self.dir)
        self.fx.package("scancraft-aaa")
        self.fx.package("scancraft-bbb", deps=("scancraft-aaa",))
        w(self.dir, "crates/scancraft-aaa/src/lib.rs", "mod core;\n")
        w(self.dir, "crates/scancraft-aaa/src/core.rs", """
#[test]
fn aaa_core_test() {}
pub fn value() -> i32 { 1 }
""")
        w(self.dir, "crates/scancraft-bbb/src/lib.rs", """
use scancraft_aaa::core::value;
mod user;
#[test]
fn bbb_lib_test() { assert_eq!(value(), 1); }
""")
        w(self.dir, "crates/scancraft-bbb/src/user.rs", """
use scancraft_aaa::core::value;
#[test]
fn bbb_user_test() { assert_eq!(value(), 1); }
""")
        self.fx.lib("scancraft-aaa", "scancraft_aaa", "crates/scancraft-aaa/src/lib.rs",
                    {"core::aaa_core_test": "0.5"})
        self.fx.lib("scancraft-bbb", "scancraft_bbb", "crates/scancraft-bbb/src/lib.rs",
                    {"bbb_lib_test": "0.5", "user::bbb_user_test": "0.5"})
        self.repo = self.fx.repo()

    def test_attribution(self):
        self.assertEqual(self.repo.test_files.get("core::aaa_core_test"),
                         ["crates/scancraft-aaa/src/core.rs"])
        self.assertEqual(self.repo.test_files.get("user::bbb_user_test"),
                         ["crates/scancraft-bbb/src/user.rs"])

    def test_cross_crate_reference_edge(self):
        # bbb's files reference aaa's core module
        refs = self.repo.file_refs.get("crates/scancraft-bbb/src/user.rs", set())
        self.assertIn("crates/scancraft-aaa/src/core.rs", refs)

    def test_reverse_closure_crosses_crates(self):
        closure = self.repo.reverse_closure({"crates/scancraft-aaa/src/core.rs"})
        self.assertIn("crates/scancraft-bbb/src/user.rs", closure)
        self.assertIn("crates/scancraft-bbb/src/lib.rs", closure)

    def test_package_of_file(self):
        self.assertEqual(self.repo.package_of_file("crates/scancraft-aaa/src/core.rs"),
                         "scancraft-aaa")
        self.assertEqual(self.repo.package_of_file("crates/scancraft-bbb/src/lib.rs"),
                         "scancraft-bbb")


class SelectChanged(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="plan-test-")
        self.addCleanup(shutil.rmtree, self.dir, True)
        self.fx = Fixture(self.dir)
        self.fx.package("scancraft-aaa")
        self.fx.package("scancraft-bbb", deps=("scancraft-aaa",))
        self.fx.package("scancraft", deps=("scancraft-aaa", "scancraft-bbb"), subdir="apps")
        # aaa: lib with two modules
        w(self.dir, "crates/scancraft-aaa/src/lib.rs", "mod core;\nmod util;\n")
        w(self.dir, "crates/scancraft-aaa/src/core.rs", "#[test]\nfn aaa_core_test() {}\n")
        w(self.dir, "crates/scancraft-aaa/src/util.rs", "#[test]\nfn aaa_util_test() {}\n")
        # bbb: lib whose user module references aaa
        w(self.dir, "crates/scancraft-bbb/src/lib.rs", "mod user;\n#[test]\nfn bbb_lib_test() {}\n")
        w(self.dir, "crates/scancraft-bbb/src/user.rs",
          "use scancraft_aaa::core;\n#[test]\nfn bbb_user_test() {}\n")
        # the app: main.rs with two modules; app.rs references model.rs
        w(self.dir, "apps/scancraft/src/main.rs", "mod app;\nmod model;\nmod leaf;\n")
        w(self.dir, "apps/scancraft/src/app.rs",
          "use crate::model::M;\n#[test]\nfn app_slow() {}\n#[test]\nfn app_fast() {}\n")
        w(self.dir, "apps/scancraft/src/model.rs",
          "pub struct M;\n#[test]\nfn model_slow() {}\n#[test]\nfn model_fast() {}\n")
        w(self.dir, "apps/scancraft/src/leaf.rs",
          "#[test]\nfn leaf_slow() {}\n#[test]\nfn leaf_fast() {}\n")
        self.fx.lib("scancraft-aaa", "scancraft_aaa", "crates/scancraft-aaa/src/lib.rs",
                    {"core::aaa_core_test": "1.0", "util::aaa_util_test": "2.0"})
        self.fx.lib("scancraft-bbb", "scancraft_bbb", "crates/scancraft-bbb/src/lib.rs",
                    {"bbb_lib_test": "1.0", "user::bbb_user_test": "3.0"})
        app_pkg = self.fx.packages["scancraft"]
        app_pkg.targets.append(plan.Target(
            "scancraft", ["bin"], os.path.join(self.dir, "apps/scancraft/src/main.rs"), True))
        prog = plan.Program("scancraft", "scancraft", "bin", "apps/scancraft/src/main.rs",
                            "apps/scancraft/src")
        prog.tests = {"app::app_slow": "5.0", "app::app_fast": "0.1", "app::app_slow2": "8.0",
                      "model::model_slow": "5.0", "model::model_fast": "0.1",
                      "model::model_huge": "30.0",
                      "leaf::leaf_slow": "5.0", "leaf::leaf_fast": "0.1"}
        self.fx.programs[("scancraft", "scancraft")] = prog
        self.repo = self.fx.repo()
        self.programs = self.fx.programs

    def select(self, touched):
        return plan.select_changed(self.repo, self.programs, touched)

    def group_tests(self, groups):
        """gid -> set of (pkg, target, name) the plan would run."""
        out = {}
        for g in groups:
            s = set()
            for (pkg, target, mode, tests) in g.runs:
                prog = self.programs[(pkg, target)]
                names = sorted(prog.tests) if mode == "whole" else list(tests)
                for n in names:
                    s.add((pkg, target, n))
            out[g.gid] = s
        return out

    def test_docs_only_runs_nothing(self):
        decision, groups, reasons, _w = self.select(["docs/STATUS.md", "README.md"])
        self.assertEqual(decision, "none")
        self.assertEqual(groups, [])

    def test_cargo_toml_means_full(self):
        decision, _g, reasons, _w = self.select(["crates/scancraft-aaa/src/core.rs", "Cargo.lock"])
        self.assertEqual(decision, "full")

    def test_unknown_file_means_full(self):
        decision, _g, _r, _w = self.select(["tools/eval/run.sh"])
        self.assertEqual(decision, "full")

    def test_core_means_full(self):
        decision, _g, _r, _w = self.select(["crates/scancraft-core/src/lib.rs"])
        self.assertEqual(decision, "full")

    def test_leaf_crate_runs_its_tests_and_dependents_core(self):
        decision, groups, _r, _w = self.select(["crates/scancraft-aaa/src/util.rs"])
        self.assertEqual(decision, "selective")
        gt = self.group_tests(groups)
        all_tests = set()
        for s in gt.values():
            all_tests |= s
        # the touched crate: all its tests
        self.assertIn(("scancraft-aaa", "scancraft_aaa", "core::aaa_core_test"), all_tests)
        self.assertIn(("scancraft-aaa", "scancraft_aaa", "util::aaa_util_test"), all_tests)
        # the dependent bbb: core group (fast smoke tests), not necessarily everything
        bbb_tests = {t for (p, _t, t) in all_tests if p == "scancraft-bbb"}
        self.assertTrue(bbb_tests, "dependent core group must not be empty")
        self.assertLessEqual(len(bbb_tests), 2)

    def test_cross_crate_reference_selects_the_referencing_test(self):
        # fault in aaa/core.rs: bbb/user.rs references it -> bbb_user_test must be chosen
        decision, groups, _r, _w = self.select(["crates/scancraft-aaa/src/core.rs"])
        gt = self.group_tests(groups)
        all_tests = set()
        for s in gt.values():
            all_tests |= s
        self.assertIn(("scancraft-bbb", "scancraft_bbb", "user::bbb_user_test"), all_tests)

    def test_app_leaf_file_selects_its_module_plus_core_not_the_whole_app(self):
        decision, groups, _r, _w = self.select(["apps/scancraft/src/leaf.rs"])
        self.assertEqual(decision, "selective")
        gt = self.group_tests(groups)
        all_tests = set()
        for s in gt.values():
            all_tests |= s
        app_tests = {t for (p, _t, t) in all_tests if p == "scancraft"}
        self.assertIn("leaf::leaf_slow", app_tests)
        self.assertIn("leaf::leaf_fast", app_tests)
        # the whole app must NOT be selected for a leaf file: the core group holds the
        # fast tests and one representative per module, not every slow test
        self.assertLess(len(app_tests), 8)
        self.assertNotIn("model::model_huge", app_tests)
        self.assertNotIn("app::app_slow2", app_tests)

    def test_app_central_file_selects_its_users(self):
        # model.rs is used by app.rs -> app_test must be chosen too
        decision, groups, _r, _w = self.select(["apps/scancraft/src/model.rs"])
        gt = self.group_tests(groups)
        all_tests = set()
        for s in gt.values():
            all_tests |= s
        app_tests = {t for (p, _t, t) in all_tests if p == "scancraft"}
        self.assertIn("model::model_slow", app_tests)
        self.assertIn("app::app_slow", app_tests)

    def test_app_referencing_tests_are_not_added_twice(self):
        # an app file touched: the tests of the app files referencing it come from the
        # app step only, never a second time from the crate-reference step
        decision, groups, _r, _w = self.select(["apps/scancraft/src/model.rs"])
        names = [g.name for g in groups]
        self.assertNotIn("scancraft: tests of files referencing the change", names)
        gt = self.group_tests(groups)
        all_tests = set()
        for s in gt.values():
            all_tests |= s
        self.assertIn(("scancraft", "scancraft", "app::app_slow"), all_tests)

    def test_script_change_runs_self_tests(self):
        decision, groups, _r, _w = self.select(["tools/test/plan.py"])
        self.assertEqual(decision, "selective")
        self.assertTrue(any(g.script for g in groups))


class CoreGroup(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="plan-test-")
        self.addCleanup(shutil.rmtree, self.dir, True)
        self.fx = Fixture(self.dir)
        self.fx.package("scancraft-aaa")
        w(self.dir, "crates/scancraft-aaa/src/lib.rs", "mod m1;\nmod m2;\n")
        w(self.dir, "crates/scancraft-aaa/src/m1.rs", "#[test]\nfn t1() {}\n#[test]\nfn t2() {}\n")
        w(self.dir, "crates/scancraft-aaa/src/m2.rs", "#[test]\nfn t3() {}\n")
        self.fx.lib("scancraft-aaa", "scancraft_aaa", "crates/scancraft-aaa/src/lib.rs", {
            "m1::t1": "0.1", "m1::t1b": "0.5", "m1::t2": "5.0", "m2::t3": "0.2",
            "m2::mid": "7.0", "m1::slow": "60.0", "m1::ign": "ignored",
            "m1::bad": "FAILED:0.2",
        })
        integ = plan.Program("scancraft-aaa", "integ", "test",
                             "crates/scancraft-aaa/tests/integ.rs", "crates/scancraft-aaa/tests")
        integ.tests = {"it::fast": "0.3", "it::mid": "4.0", "it::mid2": "6.0", "it::slow": "30.0"}
        self.fx.programs[("scancraft-aaa", "integ")] = integ
        self.repo = self.fx.repo()

    def test_every_fast_test_runs(self):
        names = plan.core_group_tests(self.repo, "scancraft-aaa", self.fx.programs)
        self.assertIn("m1::t1", names)      # 0.1 s: fast
        self.assertIn("m1::t1b", names)     # 0.5 s: fast, though not the fastest of m1
        self.assertIn("m2::t3", names)      # 0.2 s: fast
        self.assertIn("it::fast", names)    # 0.3 s: fast, in the integration program

    def test_module_and_program_representatives(self):
        names = plan.core_group_tests(self.repo, "scancraft-aaa", self.fx.programs)
        self.assertIn("m1::t2", names)      # fastest of m1 in (1 s, 10 s]
        self.assertIn("m2::mid", names)     # fastest of m2 in (1 s, 10 s]
        self.assertIn("it::mid", names)     # fastest of the integration program in (1 s, 10 s]
        self.assertNotIn("it::mid2", names)  # slower than the program's representative

    def test_slow_ignored_and_failed_stay_out(self):
        names = plan.core_group_tests(self.repo, "scancraft-aaa", self.fx.programs)
        self.assertNotIn("m1::slow", names)  # over the 10 s cap
        self.assertNotIn("it::slow", names)  # over the 10 s cap
        self.assertNotIn("m1::ign", names)   # ignored
        self.assertNotIn("m1::bad", names)   # failed when the map was measured


class Parts(unittest.TestCase):
    def test_every_test_exactly_once_and_deterministic(self):
        items = [("t%d" % i, float(i % 7), False) for i in range(50)]
        items += [("ig%d" % i, None, True) for i in range(5)]
        parts1, sums1 = plan.assign_parts(items, 4)
        parts2, sums2 = plan.assign_parts(items, 4)
        self.assertEqual(parts1, parts2)
        flat = [x for p in parts1 for x in p]
        self.assertEqual(len(flat), len(set(flat)))
        self.assertEqual(set(flat), {n for n, _s, _i in items})
        # ignored tests are spread over the parts
        ig_parts = {i for i, p in enumerate(parts1) for n in p if n.startswith("ig")}
        self.assertGreaterEqual(len(ig_parts), 2)

    def test_balance(self):
        items = [("t%d" % i, 10.0, False) for i in range(10)]
        parts, sums = plan.assign_parts(items, 3)
        self.assertLessEqual(max(sums) - min(sums), 10.0)

    def test_unknown_times_get_a_default(self):
        items = [("a", None, False), ("b", 1.0, False)]
        parts, sums = plan.assign_parts(items, 2)
        self.assertEqual(sorted(len(p) for p in parts), [1, 1])


class RealClassification(unittest.TestCase):
    def test_skip_markers_from_the_real_repo(self):
        cases = [
            "SCANCRAFT_ALIGN_DATA is not set; skipping",
            "SCANCRAFT_SCRAPER_DATA is not set (tools/testdata/fetch.sh revo-scraper-v1): skipped",
            "SCANCRAFT_ALIGN_DATA or SCANCRAFT_SOLID_OUT is not set; skipping",
            "SCANCRAFT_USB_DATA is not set; skipping this test",
        ]
        for text in cases:
            status, _d = plan.classify_real_output(text, 0, "test result: ok. 1 passed; 0 failed")
            self.assertEqual(status, "not_run", text)

    def test_passed_failed_nothing(self):
        self.assertEqual(plan.classify_real_output("", 0, "test result: ok. 1 passed; 0 failed")[0],
                         "passed")
        self.assertEqual(plan.classify_real_output("panicked", 101, "test result: FAILED. 0 passed; 1 failed")[0],
                         "failed")
        self.assertEqual(plan.classify_real_output("", 0, "test result: ok. 0 passed; 0 failed; 3 filtered out")[0],
                         "not_run")
        self.assertEqual(plan.classify_real_output("", 101, "")[0], "failed")


class FindRealTests(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="plan-test-")
        self.addCleanup(shutil.rmtree, self.dir, True)
        self.fx = Fixture(self.dir)
        self.fx.package("scancraft-aaa")
        w(self.dir, "crates/scancraft-aaa/src/lib.rs", "mod real;\nmod gpu;\n")
        w(self.dir, "crates/scancraft-aaa/src/real.rs", """
fn setup() -> Option<i32> {
    let v = std::env::var_os("SCANCRAFT_ALIGN_DATA")?;
    let o = std::env::var_os("SCANCRAFT_SOLID_OUT");
    eprintln!("SCANCRAFT_ALIGN_DATA is not set; skipping");
    Some(1)
}
#[test]
#[ignore = "needs the Revo scans (SCANCRAFT_ALIGN_DATA)"]
fn real_test() { let _ = setup(); }
#[test]
#[ignore = "slow"]
fn helper_only_test() { let _ = setup(); }
#[test]
fn plain_test() {}
""")
        w(self.dir, "crates/scancraft-aaa/src/gpu.rs", """
#[test]
#[ignore = "needs a GPU"]
fn gpu_test() {}
""")
        self.fx.lib("scancraft-aaa", "scancraft_aaa", "crates/scancraft-aaa/src/lib.rs", {
            "real::real_test": "ignored", "real::helper_only_test": "ignored",
            "real::plain_test": "0.1", "gpu::gpu_test": "ignored",
        })
        self.repo = self.fx.repo()

    def test_finds_the_data_test_through_its_helper(self):
        found = plan.find_real_tests(self.repo, self.fx.programs)
        names = {f["test"] for f in found}
        self.assertIn("real::real_test", names)
        self.assertNotIn("gpu::gpu_test", names)
        self.assertNotIn("real::plain_test", names)
        entry = [f for f in found if f["test"] == "real::real_test"][0]
        self.assertEqual(entry["vars"], ["SCANCRAFT_ALIGN_DATA"])
        # the same-file helper walk widens the variables it runs with
        self.assertIn("SCANCRAFT_SOLID_OUT", entry["all_vars"])

    def test_a_helper_alone_does_not_select(self):
        """Reason and own body name no published var: not on the published scans."""
        found = plan.find_real_tests(self.repo, self.fx.programs)
        names = {f["test"] for f in found}
        self.assertNotIn("real::helper_only_test", names)

    def test_called_functions_prefilter_is_exact(self):
        """called_functions must find exactly what the naive all-names scan finds."""
        fn_index = {name: [("f.rs", "")] for name in
                    ("foo", "bar", "baz", "setup", "helper")}
        bodies = [
            "fn a() { foo(); bar (); }",
            "fn b() { x.baz(); a::setup(); }",
            "fn c() { let foobar = 1; let _foo = 2; foo; }",
            "fn d() { helper(\n    1); }",
            'fn e() { println!("foo( not a call"); }',
            "fn f() { foox(); xfoo(); }",
        ]
        for body in bodies:
            naive = sorted(n for n in fn_index if plan.call_re(n).search(body))
            fast = sorted(plan.called_functions(body, fn_index, "skipme"))
            self.assertEqual(naive, fast, body)
        self.assertEqual(plan.called_functions("fn a() { foo(); }", fn_index, "foo"), [])


class FindRealTestsResolution(unittest.TestCase):
    """Same-file helpers widen the vars; other files' same-named helpers do not."""

    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="plan-test-")
        self.addCleanup(shutil.rmtree, self.dir, True)
        self.fx = Fixture(self.dir)
        self.fx.package("scancraft-aaa")
        w(self.dir, "crates/scancraft-aaa/src/lib.rs", "mod real;\nmod other;\n")
        w(self.dir, "crates/scancraft-aaa/src/real.rs", """
fn files() -> Option<i32> {
    let v = std::env::var_os("SCANCRAFT_SCRAPER_DATA")?;
    Some(1)
}
#[test]
#[ignore = "needs SCANCRAFT_SCRAPER_DATA"]
fn scraper_test() { let _ = files(); }
#[test]
#[ignore = "needs SCANCRAFT_ALIGN_DATA"]
fn cross_test() { let _ = shared(); }
""")
        w(self.dir, "crates/scancraft-aaa/src/other.rs", """
fn files() -> i32 {
    std::env::var_os("SCANCRAFT_ALIGN_DATA").map(|_| 1).unwrap_or(0)
}
fn shared() -> i32 {
    std::env::var_os("SCANCRAFT_USB_DATA").map(|_| 1).unwrap_or(0)
}
""")
        self.fx.lib("scancraft-aaa", "scancraft_aaa", "crates/scancraft-aaa/src/lib.rs",
                    {"real::scraper_test": "ignored", "real::cross_test": "ignored"})
        self.repo = self.fx.repo()

    def test_other_files_same_named_helper_is_not_explored(self):
        """real.rs defines files() itself: other.rs's files() (ALIGN_DATA) stays out."""
        found = plan.find_real_tests(self.repo, self.fx.programs)
        entry = [f for f in found if f["test"] == "real::scraper_test"]
        self.assertEqual(len(entry), 1)
        self.assertEqual(entry[0]["vars"], ["SCANCRAFT_SCRAPER_DATA"])

    def test_cross_file_helper_is_not_walked(self):
        """shared() lives only in other.rs (USB_DATA): the vars stay what the reason names."""
        found = plan.find_real_tests(self.repo, self.fx.programs)
        entry = [f for f in found if f["test"] == "real::cross_test"]
        self.assertEqual(len(entry), 1)
        self.assertEqual(entry[0]["vars"], ["SCANCRAFT_ALIGN_DATA"])


class Executables(unittest.TestCase):
    def test_cargo_json_filtering(self):
        lines = [
            '{"reason":"compiler-artifact","package_id":"path+file:///r/crates/aaa#aaa@0.1.0",'
            '"target":{"name":"aaa","kind":["lib"],"test":true},'
            '"profile":{"test":true},"executable":"/t/aaa-1"}',
            # a dependency built as a plain lib: profile.test false -> skipped
            '{"reason":"compiler-artifact","package_id":"registry+x#dep@1.0.0",'
            '"target":{"name":"dep","kind":["lib"],"test":true},'
            '"profile":{"test":false},"executable":null}',
            # an example: target.test false -> skipped
            '{"reason":"compiler-artifact","package_id":"path+file:///r/crates/aaa#aaa@0.1.0",'
            '"target":{"name":"ex","kind":["example"],"test":false},'
            '"profile":{"test":true},"executable":"/t/ex-1"}',
            '{"reason":"build-script-executed"}',
            'not json',
        ]
        out = plan.parse_executables(lines)
        self.assertEqual(len(out), 1)
        self.assertEqual(out[0][:3], ("aaa", "aaa", "lib"))
        self.assertEqual(out[0][3], "/t/aaa-1")


class PlanRoundTrip(unittest.TestCase):
    def test_emit_and_pretty_parse(self):
        # a small plan through emit_plan must keep TEST lines with pkg/target/status
        dir_ = tempfile.mkdtemp(prefix="plan-test-")
        self.addCleanup(shutil.rmtree, dir_, True)
        fx = Fixture(dir_)
        fx.package("scancraft-aaa")
        w(dir_, "crates/scancraft-aaa/src/lib.rs", "#[test]\nfn t() {}\n")
        fx.lib("scancraft-aaa", "scancraft_aaa", "crates/scancraft-aaa/src/lib.rs", {"t": "1.0"})
        repo = fx.repo()
        groups = plan.select_full(fx.programs)
        out = []
        plan.emit_plan("full", groups, ["r"], [], fx.programs, repo, out)
        text = "\n".join(out)
        self.assertIn("DECISION\tfull", text)
        self.assertIn("BUILD\tscancraft-aaa\t--lib", text)
        self.assertIn("RUN\tg1\tscancraft-aaa\tscancraft_aaa\twhole", text)
        self.assertIn("TEST\tg1\tscancraft-aaa\tscancraft_aaa\tt\t1.0", text)
        self.assertIn("PROGRAM\tscancraft-aaa\tscancraft_aaa\tlib\tcrates/scancraft-aaa/src/lib.rs\tcrates/scancraft-aaa/src", text)


if __name__ == "__main__":
    unittest.main(verbosity=2)
