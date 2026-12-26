#!/usr/bin/env python3
"""Planning for tools/test/run.sh: which tests a change can break.

Pure functions plus a thin command line used by run.sh (bash). The command line
prints a line-based plan (tab separated) that run.sh executes:

    DECISION   selective|full|none
    REASON     <free text>                 (repeatable)
    WARNING    <free text>                 (repeatable)
    GROUP      <gid>\t<name>\t<expected s>\t<estimated s>\t<reason>
    BUILD      <package>\t<cargo target flags, space separated>
    RUN        <gid>\t<package>\t<target>\t<whole|names>
    TEST       <gid>\t<test name>\t<seconds|ignored|unknown>
    PROGRAM    <package>\t<target>\t<kind>\t<root file>\t<package dir>
    SCRIPT     <gid>                       (run the script's own Python tests)
    FETCH      <set name>                  (real mode)
    ENV        <var>\t<set>/<suffix>       (real mode; value = $dest/<set>/<suffix>)
    REALTEST   <gid>\t<package>\t<target>\t<test name>\t<var,var>
    NOTSELECTED <package>\t<target>\t<test name>   (real mode: ignored, not on published scans)

Subcommands: changed, full, real, executables, drift, check, program-tests.
Only the standard library. Works on Python 3.8+ (Git Bash on Windows and Linux).

The map file (tools/test/test-map-<date>.txt) is the reference list of tests:
one PROGRAM line per compiled test program and one TEST line per test, with the
measured seconds joined in from tools/test/test-times-<date>.txt. Regenerate it
with tools/test/map_tests.py after tests are added or removed; run.sh re-lists
every program it builds and widens the choice when the map has drifted.
"""

import bisect
import json
import os
import re
import subprocess
import sys

# ---------------------------------------------------------------- map file

class Program(object):
    def __init__(self, package, target, kind, root_file, package_dir):
        self.package = package
        self.target = target
        self.kind = kind          # lib | bin | test
        self.root_file = root_file  # repo-relative
        self.package_dir = package_dir  # repo-relative
        self.tests = {}           # name -> status string (seconds / "ignored" / "unknown")
        self.test_files = {}      # name -> repo-relative file (from the map, fallback attribution)

    def key(self):
        return (self.package, self.target)


def parse_map(text):
    """Parse a map file. Returns (programs dict keyed by (package, target), order list)."""
    programs = {}
    order = []
    for raw in text.splitlines():
        line = raw.rstrip("\r\n")
        if not line or line.startswith("#"):
            continue
        parts = line.split("\t")
        if parts[0] == "PROGRAM" and len(parts) >= 6:
            p = Program(parts[1], parts[2], parts[3], parts[4], parts[5])
            programs[p.key()] = p
            order.append(p.key())
        elif parts[0] == "TEST" and len(parts) >= 5:
            key = (parts[1], parts[2])
            if key in programs:
                if len(parts) >= 6:
                    programs[key].tests[parts[3]] = parts[5]
                    programs[key].test_files[parts[3]] = parts[4]
                else:
                    programs[key].tests[parts[3]] = parts[4]
    return programs, order


def load_map(path):
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        return parse_map(f.read())


def status_seconds(status):
    """Seconds of a map status string, or None when unknown/ignored."""
    if status in ("ignored", "unknown", ""):
        return None
    if status.startswith("FAILED:"):
        status = status[len("FAILED:"):]
    try:
        return float(status)
    except ValueError:
        return None


# ---------------------------------------------------------------- workspace

class Target(object):
    def __init__(self, name, kind, src_path, test):
        self.name = name
        self.kind = kind          # list of strings from cargo metadata
        self.src_path = src_path  # absolute
        self.test = test


class Package(object):
    def __init__(self, name, manifest_path, targets, deps):
        self.name = name
        self.manifest_path = manifest_path  # absolute
        self.dir = os.path.dirname(manifest_path)
        self.targets = targets      # list of Target
        self.deps = deps            # set of workspace package names (normal+dev+build)


def load_metadata(json_text):
    """Parse `cargo metadata --format-version 1 --no-deps` output."""
    m = json.loads(json_text)
    names = set(p["name"] for p in m["packages"])
    packages = {}
    for p in m["packages"]:
        targets = [Target(t["name"], t["kind"], t["src_path"], t.get("test", False))
                   for t in p["targets"]]
        deps = set(d["name"] for d in p["dependencies"] if d["name"] in names)
        packages[p["name"]] = Package(p["name"], p["manifest_path"], targets, deps)
    return packages, m["workspace_root"]


def run_cargo_metadata(root):
    out = subprocess.run(
        ["cargo", "metadata", "--format-version", "1", "--no-deps"],
        cwd=root, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if out.returncode != 0:
        raise RuntimeError("cargo metadata failed: " + out.stderr.decode("utf-8", "replace"))
    return load_metadata(out.stdout.decode("utf-8", "replace"))


def reverse_dep_closure(packages, start_names):
    """All packages that (transitively) depend on any of start_names, plus start_names."""
    rev = {}
    for name, p in packages.items():
        for d in p.deps:
            rev.setdefault(d, set()).add(name)
    seen = set(start_names)
    stack = list(start_names)
    while stack:
        cur = stack.pop()
        for nxt in rev.get(cur, ()):
            if nxt not in seen:
                seen.add(nxt)
                stack.append(nxt)
    return seen


# ---------------------------------------------------------------- source parsing

_MOD_RE = re.compile(r"^\s*(?:pub(?:\s*\([^)]*\))?\s+)?mod\s+([A-Za-z_][A-Za-z0-9_]*)\s*([;{])")
_PATH_RE = re.compile(r"#\s*\[\s*path\s*=\s*\"([^\"]+)\"\s*\]")
_INCLUDE_RE = re.compile(r"include!\s*\(\s*\"([^\"]+)\"\s*\)")
_FN_RE = re.compile(r"^\s*(?:pub(?:\s*\([^)]*\))?\s+)?(?:async\s+)?(?:const\s+)?fn\s+([A-Za-z_][A-Za-z0-9_]*)")
_ATTR_RE = re.compile(r"^\s*#\s*\[\s*([A-Za-z_][A-Za-z0-9_]*)")
_CRATE_REF_RE = re.compile(r"\bcrate::([A-Za-z_][A-Za-z0-9_]*(?:::[A-Za-z_][A-Za-z0-9_]*)*)")
_SUPER_REF_RE = re.compile(r"\b((?:super::)+)([A-Za-z_][A-Za-z0-9_]*(?:::[A-Za-z_][A-Za-z0-9_]*)*)")
_SUPER_GLOB_RE = re.compile(r"\bsuper::\s*\*")
_CRATE_GLOB_RE = re.compile(r"\bcrate::\s*\*")
_XCRATE_REF_RE = re.compile(r"\b(scancraft_[a-z0-9_]+)::([A-Za-z_][A-Za-z0-9_]*(?:::[A-Za-z_][A-Za-z0-9_]*)*)?")
_CALL_RE_CACHE = {}

DATA_VARS = [
    "SCANCRAFT_ALIGN_DATA",
    "SCANCRAFT_SCRAPER_DATA",
    "SCANCRAFT_USB_DATA",
    "SCANCRAFT_SYNTH_DATA",
    "SCANCRAFT_SAM2_DIR",
    "SCANCRAFT_SOLID_OUT",
    "SCANCRAFT_SCRAPER_OUT",
]

# vars backed by a published set in testdata/sets.txt: var -> (set, suffix below the set dir)
PUBLISHED_VARS = {
    "SCANCRAFT_ALIGN_DATA": ("revo-shell-v1", "list.txt"),
    "SCANCRAFT_SCRAPER_DATA": ("revo-scraper-v1", "list.txt"),
    "SCANCRAFT_USB_DATA": ("usb-pop4-v1", ""),
}


def strip_comments(text):
    """Remove // and /* */ comments (strings are left alone; good enough for mod parsing)."""
    out = []
    i = 0
    n = len(text)
    while i < n:
        c = text[i]
        if c == "/" and i + 1 < n and text[i + 1] == "/":
            j = text.find("\n", i)
            i = n if j < 0 else j
        elif c == "/" and i + 1 < n and text[i + 1] == "*":
            j = text.find("*/", i + 2)
            i = n if j < 0 else j + 2
        else:
            out.append(c)
            i += 1
    return "".join(out)


def match_brace(text, open_pos):
    """Position just past the matching close brace of the brace at open_pos."""
    depth = 0
    i = open_pos
    n = len(text)
    while i < n:
        c = text[i]
        if c == "{":
            depth += 1
        elif c == "}":
            depth -= 1
            if depth == 0:
                return i + 1
        elif c == '"':
            j = i + 1
            while j < n:
                if text[j] == "\\":
                    j += 1
                elif text[j] == '"':
                    break
                j += 1
            i = j
        i += 1
    return n


def call_re(name):
    r = _CALL_RE_CACHE.get(name)
    if r is None:
        r = re.compile(r"\b%s\s*\(" % re.escape(name))
        _CALL_RE_CACHE[name] = r
    return r


_IDENT_RE = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")


def called_functions(body, fn_index, skip):
    """Names in fn_index that `body` calls (call_re match), fast pre-filtered.

    call_re(name) can only match where `name` stands as its own identifier token,
    so extracting the body's identifiers first is an exact pre-filter; the call_re
    search then confirms each candidate. Without it, every body is searched with
    every function name of the program (minutes at 100% CPU on the app)."""
    out = []
    for name in set(_IDENT_RE.findall(body)):
        if name == skip or name not in fn_index:
            continue
        if call_re(name).search(body):
            out.append(name)
    return out


class FileInfo(object):
    """What one source file declares and references."""

    def __init__(self, path):
        self.path = path                # repo-relative
        self.tests = {}                 # full test name -> {"ignored": bool, "body": str}
        self.fns = {}                   # fn name -> body text
        self.refs = set()               # (package, module_path) referenced
        self.children = set()           # repo-relative files declared via mod/include
        self.data_vars = set()          # DATA_VARS mentioned anywhere in the file
        self.raw = ""


class CrateParse(object):
    """Module tree + tests + references of one program (lib, bin or integration test root)."""

    def __init__(self, root, package, root_file, module_path=""):
        self.root = root                # absolute repo root
        self.package = package
        self.root_file = root_file      # repo-relative
        self.files = {}                 # repo-relative -> FileInfo
        self.modules = {}               # module_path -> set of repo-relative files
        self.unresolved = set()
        self._parse_file(root_file, module_path, set())

    def _abspath(self, rel):
        return os.path.join(self.root, rel)

    def _read(self, rel):
        info = self.files.get(rel)
        if info is not None:
            return info
        info = FileInfo(rel)
        self.files[rel] = info
        try:
            with open(self._abspath(rel), "r", encoding="utf-8", errors="replace") as f:
                raw = f.read()
        except OSError:
            return info
        info.raw = raw
        for v in DATA_VARS:
            if v in raw:
                info.data_vars.add(v)
        return info

    def _resolve_mod_file(self, from_file, name, path_attr):
        base = os.path.dirname(from_file)
        cands = []
        if path_attr:
            cands.append(os.path.normpath(os.path.join(base, path_attr)))
        cands.append(os.path.normpath(os.path.join(base, name + ".rs")))
        cands.append(os.path.normpath(os.path.join(base, name, "mod.rs")))
        stem = os.path.splitext(os.path.basename(from_file))[0]
        cands.append(os.path.normpath(os.path.join(base, stem, name + ".rs")))
        cands.append(os.path.normpath(os.path.join(base, stem, name, "mod.rs")))
        for c in cands:
            if c in self.files or os.path.isfile(self._abspath(c)):
                return c
        return None

    def _line_index(self, text, offset):
        """Line index containing the given text offset."""
        return bisect.bisect_right(self._line_starts(text), offset) - 1

    @staticmethod
    def _line_starts(text):
        starts = [0]
        for m in re.finditer("\n", text):
            starts.append(m.end())
        return starts

    def _parse_file(self, rel, module_path, seen):
        if rel in seen:
            return
        seen.add(rel)
        info = self._read(rel)
        if not info.raw:
            return
        self.modules.setdefault(module_path, set()).add(rel)
        text = strip_comments(info.raw)
        self._parse_block(text, rel, module_path, seen, info)
        self._scan_items(info, text, module_path)
        self._scan_refs(info, module_path)

    def _parse_block(self, text, rel, module_path, seen, info):
        """Scan mod/include declarations in text (a file or an inline mod body)."""
        lines = text.splitlines()
        starts = self._line_starts(text)
        i = 0
        pending_path = None
        while i < len(lines):
            line = lines[i]
            m = _PATH_RE.search(line)
            if m:
                pending_path = m.group(1)
                i += 1
                continue
            m = _MOD_RE.match(line)
            if m:
                name, sep = m.group(1), m.group(2)
                child_path = module_path + "::" + name if module_path else name
                if sep == ";":
                    child = self._resolve_mod_file(rel, name, pending_path)
                    if child is None:
                        self.unresolved.add(child_path)
                        self.modules.setdefault(child_path, set()).add(rel)
                    else:
                        self._parse_file(child, child_path, seen)
                        # a bare `name::` usage of the declared child module is a real
                        # reference (root-scope and own-child paths need no prefix);
                        # the mod declaration alone is only a compile-level dependency
                        if re.search(r"\b%s::" % re.escape(name), info.raw):
                            info.refs.add((self.package, child_path))
                    pending_path = None
                    i += 1
                    continue
                # inline module: recurse into its body, then skip past it
                open_pos = text.find("{", starts[i])
                if open_pos < 0:
                    i += 1
                    continue
                end = match_brace(text, open_pos)
                self.modules.setdefault(child_path, set()).add(rel)
                self._parse_block(text[open_pos + 1:end - 1], rel, child_path, seen, info)
                self._scan_items(info, text[open_pos + 1:end - 1], child_path)
                self._scan_refs(info, module_path)
                pending_path = None
                i = self._line_index(text, end) + 1
                continue
            if line.strip() and not _ATTR_RE.match(line):
                pending_path = None
            m = _INCLUDE_RE.search(line)
            if m:
                inc = os.path.normpath(os.path.join(os.path.dirname(rel), m.group(1)))
                if os.path.isfile(self._abspath(inc)):
                    info.children.add(inc)
                    self._parse_file(inc, module_path, seen)
            i += 1

    def _scan_items(self, info, text, module_path):
        """Record #[test] fns and all fn bodies of this text at this module path."""
        lines = text.splitlines()
        attrs = []
        attr_lines = []
        offset = 0
        for line in lines:
            am = _ATTR_RE.match(line)
            if am:
                attrs.append(am.group(1))
                attr_lines.append(line.strip())
                offset += len(line) + 1
                continue
            fm = _FN_RE.match(line)
            if fm:
                name = fm.group(1)
                open_pos = text.find("{", offset)
                body = ""
                if open_pos >= 0:
                    body = text[open_pos:match_brace(text, open_pos)]
                info.fns.setdefault(name, body)
                if "test" in attrs:
                    full = module_path + "::" + name if module_path else name
                    reason = " ".join(l for l in attr_lines if "ignore" in l)
                    info.tests[full] = {"ignored": "ignore" in attrs,
                                        "reason": reason, "body": body}
                attrs = []
                attr_lines = []
                offset += len(line) + 1
                continue
            if line.strip() and not line.strip().startswith("//"):
                attrs = []
                attr_lines = []
            offset += len(line) + 1

    def _scan_refs(self, info, module_path):
        raw = info.raw
        pkg = self.package
        for m in _CRATE_REF_RE.finditer(raw):
            info.refs.add((pkg, m.group(1)))
        parts = module_path.split("::") if module_path else []
        parent_path = "::".join(parts[:-1])
        for m in _SUPER_REF_RE.finditer(raw):
            levels = m.group(1).count("super::")
            base = "::".join(parts[: len(parts) - levels]) if levels <= len(parts) else ""
            rest = m.group(2)
            info.refs.add((pkg, (base + "::" + rest) if base else rest))
            info.refs.add((pkg, base))          # the parent module itself is used too
        for _m in _SUPER_GLOB_RE.finditer(raw):
            info.refs.add((pkg, parent_path))   # use super::* pulls in the whole parent
        for _m in _CRATE_GLOB_RE.finditer(raw):
            info.refs.add((pkg, ""))             # use crate::* pulls in the crate root
        for m in _XCRATE_REF_RE.finditer(raw):
            info.refs.add((m.group(1), m.group(2) or ""))

    def file_of_module(self, module_path):
        """Files contributing items to a module path (longest-prefix walk)."""
        parts = module_path.split("::") if module_path else []
        for k in range(len(parts), -1, -1):
            prefix = "::".join(parts[:k])
            if prefix in self.modules:
                return set(self.modules[prefix])
        return set()

    def resolve_ref(self, ref):
        """(package, module_path) -> set of repo-relative files within this parse."""
        pkg, mod = ref
        if pkg != self.package:
            return set()
        files = self.file_of_module(mod)
        if not files:
            files = set(self.modules.get("", set()))
        return files


# ---------------------------------------------------------------- repo model

class Repo(object):
    """Workspace sources: per-program parses, file -> tests, file reference graph."""

    def __init__(self, root, packages, programs):
        self.root = os.path.abspath(root)
        self.packages = packages      # name -> Package
        self.programs = programs      # (package, target) -> Program (from the map)
        self.parses = {}              # (package, target) -> CrateParse or None
        self.file_tests = {}          # repo-relative file -> set of test names
        self.test_files = {}          # test name -> list of repo-relative files
        self.file_refs = {}           # repo-relative file -> set of repo-relative files
        self.package_of_dir = {}      # repo-relative dir -> package name
        self.code_name = {}           # code name (underscores) -> package name
        for name, p in packages.items():
            rel_dir = os.path.relpath(p.dir, self.root)
            self.package_of_dir[rel_dir] = name
            self.code_name[name.replace("-", "_")] = name
        self._build()

    def _program_root(self, prog):
        pkg = self.packages.get(prog.package)
        if pkg is None:
            return prog.root_file
        for t in pkg.targets:
            if t.name == prog.target:
                return os.path.relpath(t.src_path, self.root)
        return prog.root_file

    def _build(self):
        # pass 1: parse every program
        for key, prog in self.programs.items():
            root_file = self._program_root(prog)
            try:
                self.parses[key] = CrateParse(self.root, prog.package, root_file)
            except Exception:
                self.parses[key] = None
        # pass 2: attribute tests and build reference edges
        for key, prog in self.programs.items():
            parse = self.parses[key]
            for name in prog.tests:
                if parse is not None:
                    files = self._attribute(parse, name)
                else:
                    files = []
                if not files and name in prog.test_files:
                    files = [prog.test_files[name]]
                if not files:
                    files = [prog.root_file]
                self.test_files[name] = files
                for f in files:
                    self.file_tests.setdefault(f, set()).add(name)
            if parse is None:
                continue
            for frel, info in parse.files.items():
                targets = set()
                for ref in info.refs:
                    pkg_name = self.code_name.get(ref[0], ref[0])
                    if pkg_name == prog.package:
                        targets |= parse.resolve_ref((prog.package, ref[1]))
                    else:
                        targets |= self._resolve_xcrate(pkg_name, ref[1])
                targets |= set(info.children)
                targets.discard(frel)
                if targets:
                    self.file_refs.setdefault(frel, set()).update(targets)

    def _resolve_xcrate(self, pkg_name, mod):
        """Cross-crate references resolve against the target's lib/bin programs only
        (integration tests are separate crates and are never referenced by path)."""
        out = set()
        for key, parse in self.parses.items():
            if parse is None or parse.package != pkg_name:
                continue
            prog = self.programs.get(key)
            if prog is not None and prog.kind not in ("lib", "bin"):
                continue
            files = parse.file_of_module(mod)
            if not files:
                files = set(parse.modules.get("", set()))
            out |= files
        return out

    def _attribute(self, parse, test_name):
        """Test name -> list of files (empty means unknown -> root file, conservative)."""
        for frel, info in parse.files.items():
            if test_name in info.tests:
                return [frel]
        parts = test_name.split("::")
        for k in range(len(parts) - 1, 0, -1):
            prefix = "::".join(parts[:k])
            files = parse.modules.get(prefix)
            if files:
                return sorted(files)
        return []

    def reverse_closure(self, start_files):
        """All files that (transitively) reference any of start_files, plus start_files."""
        rev = {}
        for f, targets in self.file_refs.items():
            for t in targets:
                rev.setdefault(t, set()).add(f)
        seen = set(start_files)
        stack = list(start_files)
        while stack:
            cur = stack.pop()
            for nxt in rev.get(cur, ()):
                if nxt not in seen:
                    seen.add(nxt)
                    stack.append(nxt)
        return seen

    def direct_referencers(self, start_files):
        """Files that directly reference any of start_files, plus start_files (one hop).

        A transitive closure is not used on purpose: in the app a central module such as
        app.rs is referenced by almost every file, so a transitive closure from any file it
        uses would pull in the whole program.  "The modules that use it" means the direct
        users; a fault that only a transitive user's test catches is a known limit that the
        fault proof in docs/reports/2026-12-25-test-suite.md measures.
        """
        rev = {}
        for f, targets in self.file_refs.items():
            for t in targets:
                rev.setdefault(t, set()).add(f)
        seen = set(start_files)
        for cur in start_files:
            seen |= rev.get(cur, set())
        return seen

    def package_of_file(self, rel):
        d = os.path.dirname(rel)
        while True:
            if d in self.package_of_dir:
                return self.package_of_dir[d]
            nd = os.path.dirname(d)
            if nd == d:
                return None
            d = nd

    def programs_of_package(self, package):
        return [k for k in self.programs if k[0] == package]

    def tests_of_file(self, rel):
        return self.file_tests.get(rel, set())

    def program_of_test(self, package, test_name):
        for k in self.programs_of_package(package):
            if test_name in self.programs[k].tests:
                return k
        return None


# ---------------------------------------------------------------- selection

DEFAULT_UNKNOWN_SECONDS = 5.0
CORE_FAST_SECONDS = 1.0   # every test at or under this runs in a core group
CORE_MAX_SECONDS = 10.0   # a per-module / per-program representative may be up to this slow
WHOLE_PROGRAM_FRACTION = 0.8


def classify_file(rel):
    """-> (kind, detail). kind: doc|full|crate|crateWhole|app|script."""
    norm = rel.replace("\\", "/")
    base = os.path.basename(norm)
    if norm == "Cargo.lock" or base == "Cargo.toml":
        return ("full", "Cargo.toml/Cargo.lock changed: dependency changes can break anything")
    if base == "build.rs":
        return ("full", "build.rs changed: it runs before every compile of its package")
    if norm.startswith(".github/"):
        return ("full", "CI workflow changed")
    if norm.startswith("docs/") or norm.endswith(".md"):
        return ("doc", None)
    if norm.startswith("tools/test/"):
        return ("script", None)
    if norm.startswith("crates/scancraft-core/"):
        return ("full", "scancraft-core is shared by every crate")
    m = re.match(r"^crates/([^/]+)/(.+)$", norm)
    if m:
        rest = m.group(2)
        if rest.startswith("src/") or rest.startswith("tests/"):
            return ("crate", norm)
        return ("crateWhole", norm)
    if norm.startswith("apps/scancraft/src/"):
        return ("app", norm)
    return ("full", "unknown file (when unsure, more): " + norm)


class Group(object):
    def __init__(self, gid, name, reason):
        self.gid = gid
        self.name = name
        self.reason = reason
        self.runs = []          # list of (package, target, mode, [test names])
        self.expected = 0.0
        self.estimated = 0.0
        self.script = False

    def add(self, package, target, mode, tests, programs):
        self.runs.append((package, target, mode, tests))
        prog = programs.get((package, target))
        if prog is None:
            return
        names = list(prog.tests) if mode == "whole" else list(tests)
        for n in names:
            st = prog.tests.get(n, "unknown")
            s = status_seconds(st)
            if s is None:
                if st != "ignored":
                    self.estimated += DEFAULT_UNKNOWN_SECONDS
            else:
                self.expected += s


def core_group_tests(repo, package, programs):
    """The chosen core group of a crate: every fast test (<= CORE_FAST_SECONDS), plus the
    fastest remaining test of each top-level module of lib/bin programs and of each other
    program (<= CORE_MAX_SECONDS). A behaviour fault in a dependent crate is then caught
    by a named test, not only by one smoke test per module. Deterministic; only tests with
    saved times; ignored tests and tests that failed when the map was measured stay out."""
    picked = []
    for key in sorted(repo.programs_of_package(package)):
        prog = programs[key]
        timed = [(status_seconds(st), n) for n, st in prog.tests.items()
                 if st != "ignored" and not st.startswith("FAILED:")
                 and status_seconds(st) is not None]
        picked.extend(n for s, n in timed if s <= CORE_FAST_SECONDS)
        rest = sorted((s, n) for s, n in timed if CORE_FAST_SECONDS < s <= CORE_MAX_SECONDS)
        if prog.kind in ("lib", "bin"):
            by_mod = {}
            for s, n in rest:
                mod = n.split("::")[0]
                if mod not in by_mod:
                    by_mod[mod] = (s, n)
            picked.extend(by_mod[mod][1] for mod in sorted(by_mod))
        elif rest:
            picked.append(rest[0][1])
    seen = set()
    out = []
    for n in picked:
        if n not in seen:
            seen.add(n)
            out.append(n)
    return out


def _tests_by_program(repo, package, files, programs):
    """Map affected files of a package to per-program test name sets.
    Returns (per_prog, unknown) where per_prog: key -> set of names (None = widen to whole)."""
    per_prog = {}
    unknown = False
    for f in sorted(files):
        tests = repo.tests_of_file(f)
        if tests:
            for t in tests:
                key = repo.program_of_test(package, t)
                if key is None:
                    unknown = True
                    continue
                per_prog.setdefault(key, set()).add(t)
    return per_prog, unknown


def _add_program_selection(g, repo, package, per_prog, unknown, programs, reasons):
    for key in sorted(per_prog):
        names = per_prog[key]
        prog = programs[key]
        if None in names or unknown:
            g.add(key[0], key[1], "whole", None, programs)
            reasons.append("%s/%s: helper or unattributed file affected -> whole program"
                           % (key[0], key[1]))
        else:
            names = set(n for n in names if n)
            if len(names) >= WHOLE_PROGRAM_FRACTION * max(1, len(prog.tests)):
                g.add(key[0], key[1], "whole", None, programs)
            else:
                g.add(key[0], key[1], "names", sorted(names), programs)


def select_changed(repo, programs, touched):
    """The heart of `run.sh changed`. Returns (decision, groups, reasons, warnings)."""
    reasons = []
    warnings = []
    kinds = {}
    for rel in touched:
        kind, detail = classify_file(rel)
        kinds.setdefault(kind, []).append((rel, detail))

    if "full" in kinds:
        for rel, detail in kinds["full"]:
            reasons.append("%s -> %s" % (rel, detail))
        return ("full", [], reasons, warnings)
    if not kinds or set(kinds) <= {"doc"}:
        reasons.append("only documents touched: " + ", ".join(r for r, _ in kinds.get("doc", [])))
        return ("none", [], reasons, warnings)

    groups = []
    gid = [0]

    def new_group(name, reason):
        gid[0] += 1
        g = Group("g%d" % gid[0], name, reason)
        groups.append(g)
        return g

    if "script" in kinds:
        g = new_group("script self-tests", "tools/test changed: run the script's own tests")
        g.script = True
        reasons.append("tools/test changed: the script's own Python tests run as well")

    touched_crates = {}   # package name -> set of files
    app_files = set()
    for rel in touched:
        kind, _detail = classify_file(rel)
        if kind in ("crate", "crateWhole"):
            pkg = repo.package_of_file(rel)
            if pkg is None:
                return ("full", [], reasons + ["no package found for " + rel], warnings)
            touched_crates.setdefault(pkg, set()).add(rel)
        elif kind == "app":
            app_files.add(rel)

    # 1. touched library crates: ALL their tests (mandated: "its tests")
    for pkg in sorted(touched_crates):
        progs = repo.programs_of_package(pkg)
        if not progs:
            warnings.append("package %s has no test programs in the map" % pkg)
        g = new_group("%s: all tests (touched crate)" % pkg,
                      "touched crate: its whole test set runs")
        for key in sorted(progs):
            g.add(key[0], key[1], "whole", None, programs)
        reasons.append("%s: touched crate -> all of its test programs" % pkg)

    # 2. files that directly reference every touched file (one hop; see direct_referencers)
    start = set()
    for files in touched_crates.values():
        start |= files
    start |= app_files
    affected = repo.direct_referencers(start) if start else set()

    # 3. files that reference the change, in crates that were not touched themselves
    by_pkg = {}
    for f in sorted(affected):
        if f in start:
            continue
        p = repo.package_of_file(f)
        # the app's referencing tests are added with the app files in step 5; adding
        # them here as well would run every one of them twice
        if p is None or p in touched_crates or (p == "scancraft" and app_files):
            continue
        by_pkg.setdefault(p, set()).add(f)

    for pkg in sorted(by_pkg):
        per_prog, unknown = _tests_by_program(repo, pkg, by_pkg[pkg], programs)
        if not per_prog:
            continue
        g = new_group("%s: tests of files referencing the change" % pkg,
                      "file-reference closure: these files reference a touched file")
        _add_program_selection(g, repo, pkg, per_prog, unknown, programs, reasons)
        reasons.append("%s: %d file(s) reference the change -> %d program(s)"
                       % (pkg, len(by_pkg[pkg]), len(g.runs)))

    # 4. core groups of all dependents of the touched crates (including the app)
    dep_closure = set()
    for pkg in touched_crates:
        dep_closure |= reverse_dep_closure(repo.packages, {pkg})
    dep_closure -= set(touched_crates)
    core_done = set()
    for pkg in sorted(dep_closure):
        if pkg == "scancraft" and app_files:
            continue  # the app core group is added with the app files below
        names = core_group_tests(repo, pkg, programs)
        if not names:
            continue
        per_prog = {}
        for n in names:
            key = repo.program_of_test(pkg, n)
            if key:
                per_prog.setdefault(key, []).append(n)
        g = new_group("%s: core group (depends on the touched crate)" % pkg,
                      "chosen core group: fast smoke tests of every dependent crate")
        for key in sorted(per_prog):
            g.add(key[0], key[1], "names", sorted(per_prog[key]), programs)
        core_done.add(pkg)
        reasons.append("%s: dependent of a touched crate -> core group (%d tests)"
                       % (pkg, len(names)))

    # 5. app files: tests of the file + files referencing it + the app core group
    if app_files:
        app_affected = {f for f in affected if repo.package_of_file(f) == "scancraft"}
        per_prog, unknown = _tests_by_program(repo, "scancraft", app_affected, programs)
        if per_prog:
            g = new_group("app: test modules that use the touched file(s)",
                          "app file touched: its tests plus the tests of the modules that use it")
            _add_program_selection(g, repo, "scancraft", per_prog, unknown, programs, reasons)
            reasons.append("app: %d touched file(s), %d file(s) in the reference closure"
                           % (len(app_files), len(app_affected)))
        if "scancraft" not in core_done:
            names = core_group_tests(repo, "scancraft", programs)
            per_prog = {}
            for n in names:
                key = repo.program_of_test("scancraft", n)
                if key:
                    per_prog.setdefault(key, []).append(n)
            g = new_group("app: core group", "app file touched: the app's core group always runs")
            for key in sorted(per_prog):
                g.add(key[0], key[1], "names", sorted(per_prog[key]), programs)
            reasons.append("app: core group (%d tests)" % len(names))

    warnings.append("map-based choice: run.sh re-lists every built program and widens the choice if tests were added since the map was written")
    return ("selective", groups, reasons, warnings)


def select_full(programs):
    groups = []
    gid = 0
    for key in sorted(programs):
        gid += 1
        g = Group("g%d" % gid, "%s/%s: all tests" % (key[0], key[1]),
                  "full suite: everything .github/workflows/windows.yml runs")
        g.add(key[0], key[1], "whole", None, programs)
        groups.append(g)
    return groups


# ---------------------------------------------------------------- parts

def assign_parts(items, n):
    """items: list of (name, seconds_or_None, ignored_bool). LPT assignment, deterministic.
    Returns (parts, sums): list of n sorted name lists, and the timed sum per part.
    Every item lands in exactly one part."""
    parts = [[] for _ in range(n)]
    sums = [0.0] * n
    timed = [(s if s is not None else DEFAULT_UNKNOWN_SECONDS, name)
             for name, s, ig in items if not ig]
    timed.sort(key=lambda x: (-x[0], x[1]))
    for s, name in timed:
        i = min(range(n), key=lambda k: (sums[k], k))
        parts[i].append(name)
        sums[i] += s
    ignored = sorted(name for name, s, ig in items if ig)
    for idx, name in enumerate(ignored):
        parts[idx % n].append(name)
    for p in parts:
        p.sort()
    return parts, sums


# ---------------------------------------------------------------- real data tests

_SKIP_RE = re.compile(r"(?i)(not set|missing|no such file|not found)[^\n]*(skip|skipped|skipping)"
                      r"|(skip|skipped|skipping)[^\n]*(not set|missing|no such file|not found)")


def classify_real_output(output, rc, result_line):
    """-> (status, detail): passed | failed | not_run. A self-skip is never a pass."""
    if _SKIP_RE.search(output):
        return ("not_run", "the test skipped itself (data missing)")
    if rc != 0:
        return ("failed", "exit code %d" % rc)
    if result_line and re.search(r"\b0 passed\b", result_line) and re.search(r"\b0 failed\b", result_line):
        return ("not_run", "the test ran nothing")
    return ("passed", "")


def find_real_tests(repo, programs):
    """Ignored tests on the published scans.

    A test is selected when its ignore reason or its own body names a published
    variable (PUBLISHED_VARS). It is then run with those variables plus whatever a
    walk over the helpers defined in the test's OWN file finds — a superset is
    harmless (an extra variable set changes nothing), a missing one makes the test
    skip itself. Cross-file call resolution is deliberately not attempted: in the
    app crate generic names (new, with, apply) and dispatcher functions connect
    every test to every variable, which selected 31 tests that actually need
    models, GPUs or private recordings. A test whose data use sits only in another
    file's helpers, with a reason and a body that name no published variable,
    stays unselected."""
    out = []
    for key in sorted(programs):
        prog = programs[key]
        parse = repo.parses.get(key)
        if parse is None:
            continue
        for frel, info in parse.files.items():
            # helpers of this file only: name -> body (unique within one file)
            file_fns = dict(info.fns)
            for tname, tinfo in info.tests.items():
                if tname not in prog.tests:
                    continue
                ignored = (prog.tests[tname] == "ignored") or tinfo["ignored"]
                if not ignored:
                    continue
                reason = tinfo.get("reason", "")
                body = tinfo["body"]
                vars_found = {v for v in DATA_VARS if v in reason or v in body}
                selected = {v for v in vars_found if v in PUBLISHED_VARS}
                if not selected:
                    continue
                # same-file helper walk, only to widen the variables it runs with
                seen = set()
                stack = [(tname.split("::")[-1], body)]
                while stack:
                    fname, b = stack.pop()
                    if fname in seen:
                        continue
                    seen.add(fname)
                    for v in DATA_VARS:
                        if v in b:
                            vars_found.add(v)
                    for other in called_functions(b, file_fns, fname):
                        stack.append((other, file_fns[other]))
                published = sorted(v for v in vars_found if v in PUBLISHED_VARS)
                out.append({
                    "package": key[0], "target": key[1], "test": tname,
                    "vars": published, "file": frel,
                    "all_vars": sorted(vars_found),
                })
    return out


# ---------------------------------------------------------------- plan printing

def emit_plan(decision, groups, reasons, warnings, programs, repo, out,
              real_tests=None, fetch=None, env=None, not_selected=None):
    out.append("DECISION\t%s" % decision)
    for r in reasons:
        out.append("REASON\t%s" % r.replace("\t", " ").replace("\n", " "))
    for w in warnings:
        out.append("WARNING\t%s" % w.replace("\t", " ").replace("\n", " "))
    seen_prog = set()
    for g in groups:
        for (pkg, target, _mode, _tests) in g.runs:
            seen_prog.add((pkg, target))
    if real_tests:
        for rt in real_tests:
            seen_prog.add((rt["package"], rt["target"]))
    for key in sorted(seen_prog):
        prog = programs.get(key)
        if prog is None:
            continue
        out.append("PROGRAM\t%s\t%s\t%s\t%s\t%s" % (prog.package, prog.target, prog.kind,
                                                    prog.root_file, prog.package_dir))
    build = {}
    for g in groups:
        for (pkg, target, _mode, _tests) in g.runs:
            build.setdefault(pkg, set()).add(target)
    if real_tests:
        for rt in real_tests:
            build.setdefault(rt["package"], set()).add(rt["target"])
    for pkg in sorted(build):
        pkg_obj = repo.packages.get(pkg)
        targets = {t.name: t for t in pkg_obj.targets} if pkg_obj else {}
        flags = []
        for target in sorted(build[pkg]):
            t = targets.get(target)
            kind = t.kind if t else []
            if "lib" in kind or "rlib" in kind:
                pair = ("--lib",)
            elif "bin" in kind:
                pair = ("--bins",)
            else:
                pair = ("--test", target)
            if pair not in flags:
                flags.append(pair)
        flat = []
        for pair in flags:
            flat.extend(pair)
        out.append("BUILD\t%s\t%s" % (pkg, " ".join(flat)))
    for g in groups:
        if not g.runs and not g.script:
            continue
        out.append("GROUP\t%s\t%s\t%.1f\t%.1f\t%s" % (g.gid, g.name.replace("\t", " "),
                                                       g.expected, g.estimated,
                                                       g.reason.replace("\t", " ")))
        if g.script:
            out.append("SCRIPT\t%s" % g.gid)
        for (pkg, target, mode, tests) in g.runs:
            out.append("RUN\t%s\t%s\t%s\t%s" % (g.gid, pkg, target, mode))
            prog = programs.get((pkg, target))
            if prog is None:
                continue
            names = sorted(prog.tests) if mode == "whole" else list(tests)
            for n in names:
                out.append("TEST\t%s\t%s\t%s\t%s\t%s" % (g.gid, pkg, target, n,
                                                             prog.tests.get(n, "unknown")))
    if fetch:
        for s in fetch:
            out.append("FETCH\t%s" % s)
    if env:
        for var, (setname, suffix) in env:
            out.append("ENV\t%s\t%s/%s" % (var, setname, suffix))
    if real_tests:
        for idx, rt in enumerate(real_tests):
            g = "r%d" % (idx + 1)
            out.append("GROUP\t%s\treal: %s\t0.0\t0.0\tignored test on the published scans (%s)"
                       % (g, rt["test"], ", ".join(rt["vars"])))
            out.append("TEST\t%s\t%s\t%s\t%s\tignored" % (g, rt["package"], rt["target"], rt["test"]))
            out.append("REALTEST\t%s\t%s\t%s\t%s\t%s" % (g, rt["package"], rt["target"],
                                                         rt["test"], ",".join(rt["vars"])))
    if not_selected:
        for (pkg, target, name) in not_selected:
            out.append("NOTSELECTED\t%s\t%s\t%s" % (pkg, target, name))
    return out


# ---------------------------------------------------------------- cargo json logs

def src_index(packages):
    """absolute target src_path -> package name, from cargo metadata."""
    idx = {}
    for name, p in packages.items():
        for t in p.targets:
            idx[os.path.normpath(t.src_path)] = name
    return idx


def _name_from_package_id(pkg_id):
    """Package name from a cargo package_id, old and new (1.99) spec formats.

    Old:  path+file:///r/crates/aaa#aaa@0.1.0   registry+x#dep@1.0.0  -> name@version
    New:  path+file:///r/apps/scancraft#0.4.0    (fragment is only the version, the
          name is the last path segment; cargo 1.99 changed the spec for path deps)
    """
    if "#" in pkg_id:
        head, frag = pkg_id.rsplit("#", 1)
        if "@" in frag:
            return frag.split("@")[0]
        path = head.split("file://")[-1]
        return path.rstrip("/").rsplit("/", 1)[-1]
    return pkg_id.split()[0] if pkg_id.split() else ""


def parse_executables(json_lines, src_idx=None):
    """cargo --message-format json log -> list of (package, target, kind, executable).

    `src_idx` maps absolute target src_path to package name (see src_index); when
    given it is authoritative, because the package_id no longer carries the name for
    path dependencies on cargo 1.99. Without it the name is parsed from package_id.
    """
    out = []
    for line in json_lines:
        line = line.strip()
        if not line:
            continue
        try:
            msg = json.loads(line)
        except ValueError:
            continue
        if msg.get("reason") != "compiler-artifact":
            continue
        exe = msg.get("executable")
        if not exe:
            continue
        target = msg.get("target", {})
        profile = msg.get("profile", {})
        if not target.get("test") or not profile.get("test"):
            continue
        name = ""
        if src_idx:
            name = src_idx.get(os.path.normpath(target.get("src_path", "")), "")
        if not name:
            name = _name_from_package_id(msg.get("package_id", ""))
        kinds = target.get("kind", [])
        kind = "lib" if ("lib" in kinds or "rlib" in kinds) else (
            "bin" if "bin" in kinds else "test")
        out.append((name, target.get("name", ""), kind, exe))
    return out


# ---------------------------------------------------------------- CLI

def _read_touched(path):
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        return [l.rstrip("\r\n") for l in f if l.strip()]


_LIST_SUMMARY_RE = re.compile(r"^\d+ tests?, \d+ benchmarks?$")


def parse_list_lines(text):
    """Parse `cargo test -- --list` output into bare test names.

    libtest prints one `<qualified::name>: test` line per test (`: benchmark` for
    benchmarks) and a trailing `<N> tests, <M> benchmarks` summary; blank lines and
    headers are skipped.  `--list` lists the non-ignored tests, `--list --ignored` the
    ignored ones.  Every consumer of a --list capture must go through this, otherwise
    the ': test' suffix and the summary line look like extra tests.
    """
    names = []
    for line in text.splitlines():
        line = line.rstrip("\r")
        if not line or _LIST_SUMMARY_RE.match(line):
            continue
        for suffix in (": test", ": benchmark"):
            if line.endswith(suffix):
                line = line[:-len(suffix)]
                break
        # a line without the suffix is already a bare name (a cleaned capture)
        if line:
            names.append(line)
    return names


def _find_map(root, map_path):
    if map_path:
        return map_path
    d = os.path.join(root, "tools", "test")
    cands = sorted(f for f in os.listdir(d)
                   if f.startswith("test-map-") and f.endswith(".txt"))
    if not cands:
        raise RuntimeError("no test-map-*.txt found in tools/test")
    return os.path.join(d, cands[-1])


def main(argv):
    cmd = argv[1] if len(argv) > 1 else ""
    args = argv[2:]

    def opt(name, default=None):
        if name in args:
            i = args.index(name)
            if i + 1 < len(args):
                return args[i + 1]
        return default

    root = os.path.abspath(opt("--root", "."))

    if cmd == "executables":
        try:
            pkgs, _ws = run_cargo_metadata(root)
            idx = src_index(pkgs)
        except Exception:
            idx = None
        with open(opt("--log"), "r", encoding="utf-8", errors="replace") as f:
            for name, target, kind, exe in parse_executables(f, idx):
                print("%s\t%s\t%s\t%s" % (name, target, kind, exe))
        return 0

    if cmd == "classify":
        # classify one real-data test run: --out FILE --rc N --result LINE
        with open(opt("--out"), "r", encoding="utf-8", errors="replace") as f:
            output = f.read()
        rc = int(opt("--rc", "0"))
        status, detail = classify_real_output(output, rc, opt("--result", ""))
        print("%s\t%s" % (status, detail))
        return 0

    if cmd == "pretty":
        # human-readable rendering of a plan file: --plan FILE
        with open(opt("--plan"), "r", encoding="utf-8", errors="replace") as f:
            lines = [l.rstrip("\r\n") for l in f]
        groups = {}
        order = []
        tests = {}
        runs = {}
        programs = {}
        for line in lines:
            p = line.split("\t")
            if not p:
                continue
            if p[0] == "DECISION":
                print("decision: %s" % p[1])
            elif p[0] == "REASON":
                print("  why: %s" % p[1])
            elif p[0] == "WARNING":
                print("  warning: %s" % p[1])
            elif p[0] == "PROGRAM":
                programs[(p[1], p[2])] = p
            elif p[0] == "GROUP":
                groups[p[1]] = p
                order.append(p[1])
            elif p[0] == "RUN":
                runs.setdefault(p[1], []).append(p)
            elif p[0] == "TEST":
                tests.setdefault(p[1], []).append(p)  # p: tag gid pkg target name status
            elif p[0] == "SCRIPT":
                print("  + script self-tests (group %s)" % p[1])
            elif p[0] == "FETCH":
                print("  fetch set: %s" % p[1])
            elif p[0] == "ENV":
                print("  env: %s=$dest/%s" % (p[1], p[2]))
            elif p[0] == "REALTEST":
                pass
            elif p[0] == "NOTSELECTED":
                pass
        not_selected = [l for l in lines if l.startswith("NOTSELECTED\t")]
        for gid in order:
            g = groups[gid]
            name = g[2]
            expected = float(g[3])
            estimated = float(g[4])
            tlist = tests.get(gid, [])
            n_run = len([t for t in tlist if t[5] != "ignored"])
            n_ign = len(tlist) - n_run
            mins = expected / 60.0
            est = (" (+%.1f min estimated for %d tests without saved times)"
                   % (estimated / 60.0, len([t for t in tlist if t[5] == "unknown"])) if estimated else "")
            print("group %s: %s" % (gid, name))
            print("  %d tests to run%s, %d ignored; expected %.1f min single-threaded%s"
                  % (n_run, "", n_ign, mins, est))
            print("  reason: %s" % g[5])
            for r in runs.get(gid, []):
                prog = programs.get((r[2], r[3]))
                where = "%s/%s" % (r[2], r[3])
                if r[4] == "whole":
                    print("  run %s: whole program" % where)
                else:
                    names = [t[4] for t in tlist if t[5] != "ignored" and t[2] == r[2] and t[3] == r[3]]
                    print("  run %s: %d selected tests" % (where, len(names)))
                    for n in names:
                        print("    %s" % n)
        if not_selected:
            print("ignored tests NOT selected by `real` (need GPU, models or other data): %d"
                  % len(not_selected))
            for l in not_selected:
                p = l.split("\t")
                print("    %s/%s %s" % (p[1], p[2], p[3]))
        return 0

    map_path = _find_map(root, opt("--map"))
    programs, _order = load_map(map_path)
    if cmd == "program-tests":
        prog = programs.get((opt("--package"), opt("--target")))
        if prog:
            for n in sorted(prog.tests):
                print("%s\t%s" % (n, prog.tests[n]))
        return 0

    if cmd == "names":
        # print the bare test names of a raw `cargo test -- --list` capture
        with open(opt("--list"), "r", encoding="utf-8", errors="replace") as f:
            for n in parse_list_lines(f.read()):
                print(n)
        return 0

    if cmd == "drift":
        prog = programs.get((opt("--package"), opt("--target")))
        with open(opt("--list"), "r", encoding="utf-8", errors="replace") as f:
            fresh = set(parse_list_lines(f.read()))
        mapped = set(prog.tests) if prog else set()
        for n in sorted(fresh - mapped):
            print("EXTRA\t%s" % n)
        for n in sorted(mapped - fresh):
            print("MISSING\t%s" % n)
        return 0

    if cmd == "check":
        # prove the map and the part assignment against fresh --list outputs.
        # --lists DIR holds one file per program named <package>__<target>.list
        lists_dir = opt("--lists")
        n = int(opt("--parts", "4"))
        fresh_programs = {}
        for fn in sorted(os.listdir(lists_dir)):
            if not fn.endswith(".list"):
                continue
            key = tuple(fn[:-5].split("__", 1))
            with open(os.path.join(lists_dir, fn), "r", encoding="utf-8", errors="replace") as f:
                fresh_programs[key] = set(parse_list_lines(f.read()))
        problems = []
        all_fresh = set()
        for key, names in fresh_programs.items():
            all_fresh |= names
            mapped = set(programs[key].tests) if key in programs else set()
            for name in sorted(names - mapped):
                problems.append("EXTRA (not in map, so not assigned to any part): %s/%s %s"
                                % (key[0], key[1], name))
            for name in sorted(mapped - names):
                problems.append("MISSING (in map but not in the binary): %s/%s %s"
                                % (key[0], key[1], name))
        for key in programs:
            if key not in fresh_programs:
                problems.append("NOT LISTED (program missing from --lists): %s/%s" % key)
        # assignment over the fresh lists, times from the map
        items = []
        for name in sorted(all_fresh):
            st = "unknown"
            for key in programs:
                if name in programs[key].tests:
                    st = programs[key].tests[name]
                    break
            items.append((name, status_seconds(st), st == "ignored"))
        parts, sums = assign_parts(items, n)
        flat = [x for p in parts for x in p]
        if len(flat) != len(set(flat)):
            problems.append("assignment duplicates tests")
        if set(flat) != all_fresh:
            problems.append("assignment does not cover every fresh test exactly once")
        print("check: %d programs, %d fresh tests, %d parts" % (len(fresh_programs), len(all_fresh), n))
        for i in range(n):
            print("part %d/%d: %d tests, %.1f s expected (single-threaded sum)"
                  % (i + 1, n, len(parts[i]), sums[i]))
        if sums:
            lo, hi = min(sums), max(sums)
            print("balance: min %.1f s, max %.1f s, ratio %.2f" % (lo, hi, (hi / lo) if lo > 0 else 0))
        for p in problems:
            print("PROBLEM\t%s" % p)
        print("CHECK %s" % ("FAILED" if problems else "OK"))
        return 1 if problems else 0

    packages, _ws_root = run_cargo_metadata(root)
    repo = Repo(root, packages, programs)

    if cmd == "changed":
        touched = _read_touched(opt("--touched"))
        decision, groups, reasons, warnings = select_changed(repo, programs, touched)
        if decision == "full":
            groups = select_full(programs)
            reasons.append("full suite selected (see reasons above)")
        out = []
        emit_plan(decision, groups, reasons, warnings, programs, repo, out)
        print("\n".join(out))
        return 0

    if cmd == "full":
        part = opt("--part")
        if part:
            k, n = part.split("/")
            k, n = int(k), int(n)
            if not (1 <= k <= n):
                sys.stderr.write("bad --part %s (need 1 <= K <= N)\n" % part)
                return 2
            items = []
            for key in sorted(programs):
                for name, st in programs[key].tests.items():
                    items.append((name, status_seconds(st), st == "ignored"))
            parts, sums = assign_parts(items, n)
            chosen = set(parts[k - 1])
            groups = []
            gid = 0
            for key in sorted(programs):
                prog = programs[key]
                names = [t for t in sorted(prog.tests) if t in chosen]
                if not names:
                    continue
                gid += 1
                g = Group("g%d" % gid, "%s/%s: part %d/%d" % (key[0], key[1], k, n),
                          "full suite part %d of %d (balanced by the saved times)" % (k, n))
                g.add(key[0], key[1], "names", names, programs)
                groups.append(g)
            reasons = ["part %d of %d: %d tests, expected %.1f s single-threaded"
                       % (k, n, len(chosen), sums[k - 1])]
            warnings = ["parts are computed from the map; run `run.sh full --check` to prove "
                        "coverage against a fresh `cargo test -- --list`"]
            out = []
            emit_plan("selective", groups, reasons, warnings, programs, repo, out)
            print("\n".join(out))
            return 0
        groups = select_full(programs)
        out = []
        emit_plan("full", groups,
                 ["full suite: everything .github/workflows/windows.yml runs"],
                 [], programs, repo, out)
        print("\n".join(out))
        return 0

    if cmd == "real":
        real_tests = find_real_tests(repo, programs)
        fetch = sorted({PUBLISHED_VARS[v][0] for rt in real_tests for v in rt["vars"]})
        env = sorted({(v, PUBLISHED_VARS[v]) for rt in real_tests for v in rt["vars"]})
        selected = {(rt["package"], rt["target"], rt["test"]) for rt in real_tests}
        not_selected = []
        for key in sorted(programs):
            for name, st in sorted(programs[key].tests.items()):
                if st == "ignored" and (key[0], key[1], name) not in selected:
                    not_selected.append((key[0], key[1], name))
        out = []
        emit_plan("selective", [], ["ignored tests on the published scans"],
                 ["a test that skips itself because its data is missing counts as NOT RUN, "
                  "never as passed"],
                 programs, repo, out, real_tests=real_tests, fetch=fetch, env=env,
                 not_selected=not_selected)
        print("\n".join(out))
        return 0

    sys.stderr.write("unknown command: %s\n" % cmd)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv))
