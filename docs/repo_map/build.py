"""Builds docs/repo_map.html, the map of every module, class and function and who uses whom.

    python docs/repo_map/build.py                       (needs `pip install jedi`; about 1 minute)
    python docs/repo_map/build.py trace main.py ...     run a program and add the calls it makes to traced.json

Links come from two places: jedi reads the code, and traced.json holds calls that were seen while the
program ran, which finds the ones hidden behind protocols and lists of steps. Commit first: the page
links to lines on GitHub at the current commit.
"""

import ast
import json
import re
import runpy
import subprocess
import sys
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
TRACED = HERE / "traced.json"
FILES = sorted([*ROOT.glob("src/dronesim/**/*.py"), *ROOT.glob("*.py")])
# What these names stand for where the code has no type jedi could follow; the first class with that attribute counts.
MEANS = {"run": ["MissionRunner"], "fc": ["FlightController"], "ctx": ["RoleContext"], "role": ["Role", "Track", "Script"],
         "fleet": ["FleetConfig"], "sim": ["Simulation", "FleetSimulation"], "world": ["PhysicsWorld"],
         "state": ["RigidBodyState"], "est": ["Estimate"], "estimate": ["Estimate"], "mission": ["Mission"]}
REPO = "https://github.com/yonisubin/Drone_Simulator/blob"


def first_line(node) -> str:
    """The first sentence of the docstring."""
    text = " ".join((ast.get_docstring(node) or "").split("\n\n")[0].split())
    return re.split(r"(?<=[.:]) (?=[A-Z])", text)[0]


def outline(file: Path) -> dict:
    """What a module defines: classes with their methods, and functions."""
    tree = ast.parse(file.read_text(encoding="utf-8"))
    entry = lambda x: {"n": x.name, "l": x.lineno, "e": x.end_lineno, "d": first_line(x),
                       "s": min([x.lineno, *(d.lineno for d in x.decorator_list)])}
    classes = [{**entry(c), "b": [ast.unparse(b) for b in c.bases],
                "m": [entry(f) for f in c.body if isinstance(f, ast.FunctionDef)],
                "f": [f.target.id for f in c.body if isinstance(f, ast.AnnAssign)],
                "a": sorted({n.attr for n in ast.walk(c) if isinstance(n, ast.Attribute) and isinstance(n.ctx, ast.Store)
                             and isinstance(n.value, ast.Name) and n.value.id == "self"})}
               for c in tree.body if isinstance(c, ast.ClassDef)]
    return {"p": file.relative_to(ROOT).as_posix(), "k": len(file.read_text(encoding="utf-8").splitlines()),
            "d": first_line(tree), "c": classes, "f": [entry(f) for f in tree.body if isinstance(f, ast.FunctionDef)]}


OUTLINES = {m["p"]: m for m in map(outline, FILES)}
CLASSES = {c["n"]: (p, {*c["f"], *c["a"], *(f["n"] for f in c["m"])}) for p, m in OUTLINES.items() for c in m["c"]}


def owner(path: str, line: int) -> str | None:
    """The function, method or class whose code this line is in."""
    for c in OUTLINES[path]["c"]:
        if c["s"] <= line <= c["e"]:
            return next((f"{c['n']}.{f['n']}" for f in c["m"] if f["s"] <= line <= f["e"]), c["n"])
    return next((f["n"] for f in OUTLINES[path]["f"] if f["s"] <= line <= f["e"]), None)


def read_links(file: Path) -> set:
    """(from, to, how, name) for every name in this file that jedi can follow to something in the project."""
    import jedi
    source = file.read_text(encoding="utf-8")
    script = jedi.Script(source, path=file, project=jedi.Project(ROOT, added_sys_path=[str(ROOT / "src")]))
    path, lines, links = file.relative_to(ROOT).as_posix(), source.splitlines(), set()
    tree = ast.parse(source)
    called = {id(n.func) for n in ast.walk(tree) if isinstance(n, ast.Call)}
    for n in ast.walk(tree):
        if isinstance(n, ast.Attribute):
            line, column, name = n.end_lineno, n.end_col_offset - 1, n.attr
        elif isinstance(n, ast.Name):
            line, column, name = n.lineno, n.col_offset, n.id
        else:
            continue
        column = len(lines[line - 1].encode()[:column].decode(errors="ignore"))
        try:
            found = script.goto(line, column, follow_imports=True)
        except Exception:       # jedi gives up on a few names; the traced calls fill the gaps
            continue
        if not found and isinstance(n, ast.Attribute):
            base = n.value.attr if isinstance(n.value, ast.Attribute) else getattr(n.value, "id", None)
            for c in MEANS.get(base, []):
                if c in CLASSES and name in CLASSES[c][1]:
                    links.add((f"{path}:{owner(path, line) or ''}", f"{CLASSES[c][0]}:{c}", "calls" if id(n) in called else "data", name))
                    break
        for d in found:
            target = Path(d.module_path) if d.module_path and d.line else None
            if target not in FILES:
                continue
            to_path = target.relative_to(ROOT).as_posix()
            to = owner(to_path, d.line)
            if to is None or (to_path, to) == (path, owner(path, line)) and d.type == "statement" and "." not in to:
                continue
            how = {"function": "calls", "class": "makes" if id(n) in called else "names"}.get(d.type, "data")
            if how == "data":
                to = to.split(".")[0]
                if isinstance(n, ast.Name) or to not in CLASSES:
                    continue    # a local variable
            links.add((f"{path}:{owner(path, line) or ''}", f"{to_path}:{to}", how, name))
    return links


def trace(argv: list[str]) -> None:
    seen = set()

    def profile(frame, event, _):
        if event != "call":
            return
        at = []
        for code, line in ((frame.f_code, frame.f_code.co_firstlineno), (frame.f_back and frame.f_back.f_code, frame.f_back and frame.f_back.f_lineno)):
            path = code and Path(code.co_filename)
            if path not in known:
                return
            at.append(f"{known[path]}:{owner(known[path], line) or ''}")
        seen.add((at[1], at[0]))

    known = {f: f.relative_to(ROOT).as_posix() for f in FILES}
    sys.argv, sys.path[:0] = argv, [str(ROOT), str(ROOT / "src")]
    sys.setprofile(profile)
    try:
        if argv[0] == "pytest":
            import pytest
            pytest.main(argv[1:])
        else:
            runpy.run_path(argv[0], run_name="__main__")
    finally:
        sys.setprofile(None)
        old = json.loads(TRACED.read_text()) if TRACED.exists() else []
        TRACED.write_text(json.dumps(sorted({*map(tuple, old), *seen}), indent=0))


def build() -> None:
    with ProcessPoolExecutor(4) as pool:
        links = set().union(*pool.map(read_links, FILES))
    exists = {f"{p}:{q}" for p, m in OUTLINES.items() for q in
              [*(f["n"] for f in m["f"]), *(c["n"] for c in m["c"]), *(f"{c['n']}.{f['n']}" for c in m["c"] for f in c["m"])]}
    for a, b in json.loads(TRACED.read_text()):
        if b in exists and (a in exists or a.endswith(":")):
            name = b.split(":")[1].split(".")[-1]
            links.add((a, b.rsplit(".", 1)[0], "makes", name) if name in ("__init__", "__post_init__") else (a, b, "calls", name))
    grouped = defaultdict(set)      # from -> to class or function -> how it uses it
    for a, b, how, name in links:
        path, qual = b.split(":")
        to = f"{path}:{qual.split('.')[0]}"
        if a == b or how == "data" and a.rsplit(".", 1)[0] == to:
            continue    # itself, or a class using its own data
        if how == "calls" and (a, to, "data", name) in links:
            continue    # a property reads like data
        what = "" if how in ("makes", "names") or how == "calls" and qual not in CLASSES and "." not in qual else name
        grouped[a, to].add((how, what))
    links = [[a, b, sorted(map(list, how))] for (a, b), how in sorted(grouped.items())]

    tests = {}
    for file in sorted(ROOT.glob("tests/*.py")):
        used = {f"src/{n.module.replace('.', '/')}.py" for n in ast.walk(ast.parse(file.read_text(encoding="utf-8")))
                if isinstance(n, ast.ImportFrom) and n.module and n.module.startswith("dronesim")}
        tests[file.name] = [first_line(ast.parse(file.read_text(encoding="utf-8"))), sorted(used & set(OUTLINES))]
    page = (HERE / "template.html").read_text(encoding="utf-8")
    names = {q.split(":")[1] for q in exists}
    unknown = [n for n in re.findall(r'data-q="([^"]+)"', page) if n not in names]
    assert not unknown, f"template.html names code that no longer exists: {unknown}"
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    data = {"modules": [m for m in OUTLINES.values() if m["k"]], "links": links, "tests": tests, "url": f"{REPO}/{commit}/"}
    page = page.replace("/*DATA*/null", json.dumps(data, separators=(",", ":")).replace("</", "<\\/"))
    (HERE.parent / "repo_map.html").write_text(page, encoding="utf-8")
    print(f"{len(data['modules'])} modules, {sum(len(m['c']) for m in data['modules'])} classes, {len(links)} links")


if __name__ == "__main__":
    if sys.argv[1:2] == ["trace"]:
        trace(sys.argv[2:])
    else:
        build()
