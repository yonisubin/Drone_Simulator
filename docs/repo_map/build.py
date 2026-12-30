"""Builds docs/REPO_MAP.md: Mermaid diagrams of the modules, classes and functions and who uses whom.

    python docs/repo_map/build.py                       (needs `pip install jedi`; about 1 minute)
    python docs/repo_map/build.py figures               the same diagrams as PDFs for the report (needs Node.js)
    python docs/repo_map/build.py trace main.py ...     run a program and add the calls it makes to traced.json

Links come from two places: jedi reads the code, and traced.json holds calls that were seen while the
program ran, which finds the ones hidden behind protocols and lists of steps.

Thick arrow = creates, thin = calls, dotted = is a kind of. Left out so that the rest can be seen: private
functions, input checks, exceptions, uses of data only, everything to EVERYWHERE, arrows between modules that
follow from others, and calls to a subclass by something that already calls its base class.
"""

import ast
import json
import re
import runpy
import shutil
import subprocess
import sys
import tempfile
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
TRACED = HERE / "traced.json"
FILES = sorted([*ROOT.glob("src/dronesim/**/*.py"), *ROOT.glob("*.py")])
# What these names stand for where the code has no type jedi could follow; the first class with that attribute counts.
MEANS = {"run": ["MissionRunner"], "fc": ["FlightController"], "ctx": ["RoleContext"], "role": ["Role", "Track", "Script"],
         "fleet": ["FleetConfig"], "sim": ["Simulation", "FleetSimulation"], "world": ["PhysicsWorld"],
         "state": ["RigidBodyState"], "est": ["Estimate"], "estimate": ["Estimate"], "mission": ["Mission"]}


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
        if event != "call" or "<" in frame.f_code.co_qualname:     # inline and nested functions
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

    (HERE.parent / "REPO_MAP.md").write_text(draw(links), encoding="utf-8")
    print(f"{len(CLASSES)} classes, {len(links)} links")


# Used nearly everywhere, so arrows to them would hide the rest.
EVERYWHERE = {"src/dronesim/config.py", "src/dronesim/math3d.py", "src/dronesim/hal.py"}
FLEET = "src/dronesim/fleet/"
PARTS = {        # title -> its modules
    "programs": ["main.py", "motors_to_positions.py", "plot_flight.py"],
    "simulation loop": [f"src/dronesim/{n}.py" for n in ("sim", "headless", "telemetry", "replay", "plotting")],
    "physics": "src/dronesim/physics/", "firmware": "src/dronesim/firmware/", "control": "src/dronesim/control/",
    "fleet: files and roles": [FLEET + "config.py", FLEET + "roles.py"],
    "fleet: coordinator": [FLEET + "coordinator.py", FLEET + "avoidance.py", FLEET + "formations.py"],
    "fleet: simulation and logs": [FLEET + "simulation.py", FLEET + "motor_log.py", FLEET + "flight_log.py"],
    "viz: one drone": [f"src/dronesim/viz/{n}.py" for n in ("app", "hud", "drone_model", "transforms")],
    "viz: terrain": ["src/dronesim/viz/terrain.py"],
    "viz: fleets": [f"src/dronesim/viz/{n}.py" for n in ("fleet_app", "setup_screen")],
}

TOP_DOWN = {"modules", "physics", "fleet: files and roles"}     # the others are clearer from left to right


def shown(key: str) -> bool:
    """Not helpers: private functions, functions that check input, exceptions."""
    path, name = key.split(":")
    if path in EVERYWHERE or name.endswith("Error") or name in ("number", "point", "points", ""):
        return False
    return name in CLASSES or not name.startswith("_")


def draw(links: list) -> str:
    """The modules, who creates whom, then each part with its classes [boxes] and functions (rounded)."""
    whole = lambda key: key.split(".py:")[0] + ".py:" + key.split(".py:")[1].split(".")[0]
    makes, uses, based = set(), set(), set()
    for a, b, how in links:
        a, how = whole(a), {h for h, _ in how}
        if a == b or not (shown(a) and shown(b)):
            continue
        path, name = a.split(":")
        if any(b.split(":")[1] in c["b"] for c in OUTLINES[path]["c"] if c["n"] == name):
            based.add((a, b))
        elif "makes" in how:
            makes.add((a, b))
        elif "calls" in how:
            uses.add((a, b))
    uses -= makes

    def bases(name: str) -> set:
        own = {b for c in OUTLINES[CLASSES[name][0]]["c"] if c["n"] == name for b in c["b"] if b in CLASSES}
        return own.union(*map(bases, own))

    called = {(a, b.split(":")[1]) for a, b in uses | makes}
    uses = {(a, b) for a, b in uses if b.split(":")[1] not in CLASSES
            or not any(a.split(":")[1] == c or (a, c) in called for c in bases(b.split(":")[1]))}
    ids: dict[str, str] = {}
    ident = lambda key: ids.setdefault(key, f"n{len(ids)}")
    node = lambda key: f'{ident(key)}["{key.split(":")[1]}"]' if key.split(":")[1] in CLASSES else f'{ident(key)}(["{key.split(":")[1]}"])'

    def diagram(title: str, groups: dict, edges: list) -> list[str]:
        out = ["", f"## {title}", "", "```mermaid", f"flowchart {'TB' if title in TOP_DOWN else 'LR'}"]
        for name, members in groups.items():
            out += [f'  subgraph {ident(title + name)}["{name}"]', *(f"    {m}" for m in members), "  end"]
        return out + [f"  {ident(a)} {arrow} {ident(b)}" for a, b, arrow in edges] + ["```"]

    paths = [p for p, m in OUTLINES.items() if (m["c"] or m["f"]) and p not in EVERYWHERE]
    imports = {p: set() for p in paths}
    for p in paths:
        for n in ast.walk(ast.parse((ROOT / p).read_text(encoding="utf-8"))):
            if isinstance(n, (ast.Import, ast.ImportFrom)):
                for name in [n.module] if isinstance(n, ast.ImportFrom) else [a.name for a in n.names]:
                    target = next((q for q in (f"src/{str(name).replace('.', '/')}.py", f"{name}.py") if q in imports), None)
                    if target:
                        imports[p].add(target)

    def reach(p: str) -> set:
        return set().union(*({q} | reach(q) for q in imports[p])) if imports[p] else set()

    direct = [(p, q, "-->") for p in paths for q in sorted(imports[p])      # what follows from other arrows is left out
              if not any(q in reach(r) for r in imports[p] - {q})]
    folder = lambda p: p.rpartition("/")[0].removeprefix("src/") or "programs"
    text = ["# Repo map"] + diagram("modules", {d: [f'{ident(p)}["{Path(p).name}"]' for p in paths if folder(p) == d]
                                                 for d in dict.fromkeys(map(folder, paths))}, direct)
    for title, part in PARTS.items():
        inside = [p for p in paths if (p.startswith(part) if isinstance(part, str) else p in part)]
        edges = [(a, b, arrow) for pairs, arrow in ((based, "-.->"), (makes, "==>"), (uses, "-->"))
                 for a, b in sorted(pairs) if a.split(":")[0] in inside]
        groups = {Path(p).name: [node(f"{p}:{x['n']}") for x in OUTLINES[p]["c"] + OUTLINES[p]["f"] if shown(f"{p}:{x['n']}")]
                  for p in inside}
        for b in sorted({b for _, b, _ in edges if b.split(":")[0] not in inside}):
            path = b.split(":")[0]
            groups.setdefault(path.removeprefix("src/dronesim/"), []).append(node(b))
        text += diagram(title, groups, edges)
    return "\n".join(text) + "\n"


def figures(options: list[str]) -> None:
    """docs/report/figures/map_<title>.pdf for every diagram in REPO_MAP.md. options go to mermaid-cli."""
    blocks = re.findall(r"## (.*?)\n\n```mermaid\n(.*?)```", (HERE.parent / "REPO_MAP.md").read_text(encoding="utf-8"), re.S)
    tight = {"flowchart": {"nodeSpacing": 14, "rankSpacing": 26, "padding": 6, "subGraphTitleMargin": {"top": 2, "bottom": 4}}}

    def one(title: str, code: str) -> None:
        name = "map_" + re.sub(r"\W+", "_", title)
        (folder / f"{name}.mmd").write_text(code, encoding="utf-8")
        subprocess.run([shutil.which("npx"), "-y", "@mermaid-js/mermaid-cli@12", "-i", folder / f"{name}.mmd",
                        "-c", folder / "config.json", "-o", HERE.parent / "report" / "figures" / f"{name}.pdf", *options], check=True)

    with tempfile.TemporaryDirectory() as folder, ThreadPoolExecutor(3) as pool:
        folder = Path(folder)
        (folder / "config.json").write_text(json.dumps(tight))
        list(pool.map(one, *zip(*blocks)))


if __name__ == "__main__":
    if sys.argv[1:2] == ["trace"]:
        trace(sys.argv[2:])
    elif sys.argv[1:2] == ["figures"]:
        figures(sys.argv[2:])
    else:
        build()
