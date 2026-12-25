#!/usr/bin/env python3
"""Generate tools/test/test-map-<date>.txt: the reference list of test programs and tests.

    python3 tools/test/map_tests.py --build-logs DIR [--out FILE] [--times FILE]

--build-logs DIR holds one cargo --message-format json log per package (produced by
`cargo test --release --no-run --locked -p <pkg> --lib --bins --tests --message-format json`,
the same shape run.sh uses). Every compiled test program in the logs is run with
`--list` (working directory = its package root, stdin from /dev/null) and with
`--list --ignored`; the tests are attributed to source files with tools/test/plan.py's
parser and joined with the saved per-test times by test name.

The map is the reference `run.sh` plans against. Regenerate it after tests are added
or removed, and run `run.sh full --check` to prove it against a fresh build.
Only the standard library; Python 3.8+.
"""

import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.dont_write_bytecode = True

import plan  # noqa: E402

def list_tests(exe, cwd, extra):
    """Run `<exe> --list [extra]` and return the bare test names.

    `--list` lists the non-ignored tests and `--list --ignored` the ignored ones, so the
    caller unions both.  Parsing is shared with plan.py so every --list consumer agrees.
    """
    out = subprocess.run([exe, "--list"] + extra, cwd=cwd, stdin=subprocess.DEVNULL,
                         stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    return plan.parse_list_lines(out.stdout.decode("utf-8", "replace")), out.returncode


def main(argv):
    args = argv[1:]

    def opt(name, default=None):
        if name in args:
            i = args.index(name)
            if i + 1 < len(args):
                return args[i + 1]
        return default

    root = os.path.abspath(opt("--root", "."))
    logs_dir = opt("--build-logs")
    times_path = opt("--times", os.path.join(root, "tools/test/test-times-2026-12-25.txt"))
    out_path = opt("--out", os.path.join(root, "tools/test/test-map-2026-12-25.txt"))
    if not logs_dir:
        sys.stderr.write("usage: map_tests.py --build-logs DIR [--out FILE] [--times FILE]\n")
        return 2

    packages, _ws = plan.run_cargo_metadata(root)
    src_idx = plan.src_index(packages)

    # 1. enumerate the compiled test programs from the build logs
    found = {}   # (package, target) -> (kind, executable)
    for fn in sorted(os.listdir(logs_dir)):
        if not fn.endswith(".json"):
            continue
        with open(os.path.join(logs_dir, fn), "r", encoding="utf-8", errors="replace") as f:
            for name, target, kind, exe in plan.parse_executables(f, src_idx):
                if name not in packages:
                    continue
                if not os.path.isfile(exe):
                    continue
                found[(name, target)] = (kind, exe)

    # 2. list every program
    programs = {}
    problems = []
    for key in sorted(found):
        kind, exe = found[key]
        pkg = packages[key[0]]
        pkg_dir = os.path.relpath(pkg.dir, root)
        root_file = None
        for t in pkg.targets:
            if t.name == key[1]:
                root_file = os.path.relpath(t.src_path, root)
        if root_file is None:
            root_file = ""
        prog = plan.Program(key[0], key[1], kind, root_file, pkg_dir)
        names, rc = list_tests(exe, pkg.dir, [])
        ignored, rc2 = list_tests(exe, pkg.dir, ["--ignored"])
        if rc != 0:
            problems.append("%s/%s: --list exit %d" % (key[0], key[1], rc))
        # union of both lists: depending on the libtest version --list may or may not
        # include the ignored tests, so take both and mark the ignored ones
        ignored_set = set(ignored)
        for n in sorted(set(names) | ignored_set):
            prog.tests[n] = "ignored" if n in ignored_set else "unknown"
        programs[key] = prog
        print("listed %s/%s: %d tests (%d ignored)" % (key[0], key[1], len(names), len(ignored)))

    # 3. join the saved times by test name
    times = {}
    if os.path.isfile(times_path):
        with open(times_path, "r", encoding="utf-8", errors="replace") as f:
            for line in f:
                line = line.rstrip("\r\n")
                if not line or line.startswith("#"):
                    continue
                parts = line.split("\t")
                if len(parts) >= 2:
                    times[parts[0]] = parts[1]
    matched = 0
    for prog in programs.values():
        for n in list(prog.tests):
            if n in times:
                prog.tests[n] = times[n]
                matched += 1
    print("joined %d of %d tests with the saved times" % (matched, sum(len(p.tests) for p in programs.values())))

    # 4. attribute tests to files
    repo = plan.Repo(root, packages, programs)
    unattributed = 0
    for name, files in repo.test_files.items():
        if not files:
            unattributed += 1

    # 5. write the map
    lines = []
    lines.append("# ScanCraft test map, generated by tools/test/map_tests.py on %s" % _date())
    lines.append("# Reference list for tools/test/run.sh. Regenerate after tests change;")
    lines.append("# prove it with: tools/test/run.sh full --check")
    lines.append("# PROGRAM <package>\\t<target>\\t<kind>\\t<root file>\\t<package dir>")
    lines.append("# TEST <package>\\t<target>\\t<test name>\\t<file>\\t<seconds|ignored|FAILED:seconds|unknown>")
    lines.append("# times joined from %s by test name" % os.path.basename(times_path))
    for key in sorted(programs):
        prog = programs[key]
        lines.append("PROGRAM\t%s\t%s\t%s\t%s\t%s" % (prog.package, prog.target, prog.kind,
                                                      prog.root_file, prog.package_dir))
        for n in sorted(prog.tests):
            files = repo.test_files.get(n) or [prog.root_file]
            lines.append("TEST\t%s\t%s\t%s\t%s\t%s" % (prog.package, prog.target, n,
                                                       ";".join(files), prog.tests[n]))
    with open(out_path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")
    print("wrote %s: %d programs, %d tests (%d unattributed)" % (
        out_path, len(programs), sum(len(p.tests) for p in programs.values()), unattributed))
    for p in problems:
        print("PROBLEM\t%s" % p)
    return 1 if problems else 0


def _date():
    import datetime
    return datetime.date.today().isoformat()


if __name__ == "__main__":
    sys.exit(main(sys.argv))
