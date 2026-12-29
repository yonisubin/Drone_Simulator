"""The fleet setup form without any graphics: rows, editing, validation, loading and saving.

`SetupForm` holds a fleet as the same plain dict a fleet file contains. Every edit is applied
and validated immediately, so `form.fleet` is either a ready-to-fly FleetConfig or None, with
the reason in `form.error`. The viewer draws `form.rows()` and passes keys and clicks on.
"""

from __future__ import annotations

import re
from collections.abc import Callable
from copy import deepcopy
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from dronesim.fleet.config import (
    MAX_DRONES,
    FleetConfig,
    fleet_from_dict,
    fleet_to_dict,
    load_fleet,
    save_fleet,
)
from dronesim.fleet.coordinator import fleet_layout
from dronesim.fleet.formations import FORMATIONS
from dronesim.fleet.roles import ROLES, FleetConfigError

PAD_GRID = 3.0      # m between the pads given to newly added drones
NO_ROLE = "none"


def default_fleet() -> dict:
    return fleet_to_dict(fleet_from_dict({
        "name": "my_fleet",
        "deploy_at": [0, 40],
        "drones": [{"name": "D1", "pad": [0, 0], "role": "survey"}, {"name": "D2", "pad": [3, 0], "role": "patrol"},
                   {"name": "D3", "pad": [0, 3], "role": "relay"}],
    }))


@dataclass
class Row:
    key: str
    label: str
    kind: str                       # text | choice | button
    column: str                     # fleet | drone | actions
    get: Callable[[], str] = lambda: ""
    set: Callable[[str], None] | None = None        # text rows
    step: Callable[[int], None] | None = None       # choice rows: -1 or +1
    press: Callable[[], None] | None = None         # button rows
    enabled: bool = True


def _plain(value):
    """10.0 -> 10, also inside lists and dicts."""
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    if isinstance(value, dict):
        return {k: _plain(v) for k, v in value.items()}
    return int(value) if isinstance(value, float) and value.is_integer() else value


def to_text(value) -> str:
    """A value as the user edits it: 'a: [1, 2]' rather than '{a: [1, 2]}', '1, 2' rather than '[1, 2]'."""
    if value is None:
        return ""
    value = _plain(value)
    if not isinstance(value, (list, tuple, dict)):
        return str(value)
    text = yaml.safe_dump(value, default_flow_style=True, width=10_000).strip()
    nested = isinstance(value, (list, tuple)) and any(isinstance(v, (list, tuple)) for v in value)
    return text if nested else text[1:-1]


def from_text(text: str, like: str = "scalar") -> Any:
    """Parse edited text. like: scalar | list | dict | name. Unparsable text is returned as it is, and
    validation then explains what was expected."""
    text = text.strip()
    if like == "name":
        return text
    if not text:
        return {} if like == "dict" else None
    if like == "list" and not text.startswith("["):
        text = f"[{text}]"
    if like == "dict" and not text.startswith("{"):
        text = "{" + text + "}"
    try:
        return yaml.safe_load(text)
    except yaml.YAMLError:
        return text


class SetupForm:
    def __init__(self, fleet: FleetConfig | None = None, fleet_dir: str | Path = "fleets",
                 file: str | None = None) -> None:
        """file: name of the fleet file that `fleet` came from, preselected in the file picker."""
        self.fleet_dir = Path(fleet_dir)
        self.data = fleet_to_dict(fleet) if fleet is not None else default_fleet()
        self.start_requested = False
        self.message = ""
        self.selected = 0                       # drone being edited
        self.focus = "formation.type"           # key of the focused row
        self._draft: tuple[str, str] | None = None      # (row key, text exactly as typed so far)
        self._confirm_save: Path | None = None
        self._role_memory: dict[tuple[int, str], dict] = {}  # parameters of roles switched away from
        self._refresh_files()
        if file in self.files:
            self.file = file
        self._validate()

    # --- validation -----------------------------------------------------------------------------

    def _validate(self) -> None:
        try:
            self.fleet: FleetConfig | None = fleet_from_dict(deepcopy(self.data))
            self.error = ""
        except FleetConfigError as e:
            self.fleet, self.error = None, str(e)

    def _changed(self) -> None:
        self.message = ""
        self._confirm_save = None
        self._validate()

    # --- rows -----------------------------------------------------------------------------------

    def _text(self, key: str, label: str, column: str, holder: dict, name: str, like: str = "scalar",
              optional: bool = False) -> Row:
        def set_value(text: str) -> None:
            if optional and not text.strip():
                holder.pop(name, None)
            else:
                holder[name] = from_text(text, like)

        def get() -> str:
            if self._draft is not None and self._draft[0] == key:
                return self._draft[1]
            return to_text(holder.get(name))
        return Row(key, label, "text", column, get=get, set=set_value)

    def _choice(self, key: str, label: str, column: str, options: list[str], get, choose) -> Row:
        def step(direction: int) -> None:
            if options:
                current = options.index(get()) if get() in options else -1 if direction > 0 else 0
                choose(options[(current + direction) % len(options)])
        return Row(key, label, "choice", column, get=get, step=step)

    def rows(self) -> list[Row]:
        d, f = self.data, self.data["formation"]
        env = d.setdefault("environment", {})
        rows = [
            self._choice("file", "fleet file", "fleet", self.files, lambda: self.file, self._choose_file),
            Row("load", "Load this file", "button", "fleet", press=self.load, enabled=bool(self.files)),
            self._text("name", "name", "fleet", d, "name", "name"),
            Row("count", "drones", "choice", "fleet", get=lambda: str(len(d["drones"])), step=self._step_count),
            self._choice("formation.type", "formation", "fleet", list(FORMATIONS), lambda: f["type"],
                         lambda v: f.update(type=v)),
            self._text("formation.spacing", "spacing, m", "fleet", f, "spacing"),
            self._text("formation.altitude", "altitude, m", "fleet", f, "altitude"),
            self._text("formation.heading", "heading, deg", "fleet", f, "heading"),
            self._text("formation.speed", "speed, m/s", "fleet", f, "speed"),
            self._text("formation.layer_spacing", "layer gap, m", "fleet", f, "layer_spacing"),
            self._text("deploy_at", "deploy x, y", "fleet", d, "deploy_at", "list", optional=True),
            self._text("markers", "markers", "fleet", d, "markers", "dict", optional=True),
            self._text("wind", "wind e, n, up", "fleet", env, "wind", "list", optional=True),
            self._text("gusts", "gusts, m/s", "fleet", env, "gusts", optional=True),
        ]
        drone = d["drones"][self.selected]
        names = [str(x["name"]) for x in d["drones"]]
        rows += [
            Row("drone", "editing drone", "choice", "drone",
                get=lambda: f"{names[self.selected]} ({self.selected + 1}/{len(names)})", step=self._step_drone),
            self._text(f"d{self.selected}.name", "name", "drone", drone, "name", "name"),
            self._text(f"d{self.selected}.pad", "pad x, y", "drone", drone, "pad", "list"),
            self._choice(f"d{self.selected}.role", "role", "drone", [NO_ROLE, *ROLES],
                         self._role_kind, self._choose_role),
        ]
        kind = self._role_kind()
        if kind != NO_ROLE:
            params = drone["role"][kind]
            for name, default in ROLES[kind].defaults.items():
                rows.append(self._text(f"d{self.selected}.{kind}.{name}", name, "drone", params, name,
                                       "list" if isinstance(default, list) else "scalar"))
        rows += [
            Row("save", "Save", "button", "actions", press=self.save, enabled=self.fleet is not None),
            Row("start", "START", "button", "actions", press=self.start, enabled=self.fleet is not None),
        ]
        return rows

    # --- what the rows do -----------------------------------------------------------------------

    def _role_kind(self) -> str:
        role = self.data["drones"][self.selected].get("role")
        return next(iter(role)) if role else NO_ROLE

    def _choose_role(self, kind: str) -> None:
        drone, old = self.data["drones"][self.selected], self._role_kind()
        if old != NO_ROLE:
            self._role_memory[self.selected, old] = drone["role"][old]
        drone.pop("role", None)
        if kind != NO_ROLE:
            remembered = self._role_memory.get((self.selected, kind))
            drone["role"] = {kind: remembered if remembered is not None else deepcopy(ROLES[kind].defaults)}

    def _step_drone(self, direction: int) -> None:
        self.selected = (self.selected + direction) % len(self.data["drones"])

    def _step_count(self, direction: int) -> None:
        drones = self.data["drones"]
        if direction < 0 and len(drones) > 1:
            drones.pop()
            for key in [k for k in self._role_memory if k[0] == len(drones)]:
                del self._role_memory[key]
        elif direction > 0 and len(drones) < MAX_DRONES:
            names = {str(x["name"]) for x in drones}
            name = next(f"D{i}" for i in range(1, 100) if f"D{i}" not in names)
            drones.append({"name": name, "pad": self._free_pad()})
        self.selected = min(self.selected, len(drones) - 1)

    def _free_pad(self) -> list[float]:
        """First spot on a 4-wide grid that is clear of every valid pad."""
        taken = [d["pad"] for d in self.data["drones"]
                 if isinstance(d["pad"], list) and len(d["pad"]) == 2
                 and all(isinstance(v, (int, float)) for v in d["pad"])]
        for k in range(200):
            spot = [PAD_GRID * (k % 4), PAD_GRID * (k // 4)]
            if all(np.hypot(spot[0] - x, spot[1] - y) >= PAD_GRID - 1e-9 for x, y in taken):
                return spot
        raise AssertionError("unreachable: 8 drones cannot block 200 grid spots")

    def _refresh_files(self) -> None:
        self.files = sorted(p.name for p in self.fleet_dir.glob("*.yaml"))
        self.file = self.files[0] if self.files else "(none)"

    def _choose_file(self, name: str) -> None:
        self.file = name

    def load(self) -> None:
        try:
            self.data = fleet_to_dict(load_fleet(self.fleet_dir / self.file))
        except (FleetConfigError, OSError) as e:
            self.message = f"cannot load {self.file}: {e}"
            return
        self.selected = 0
        self._role_memory.clear()
        self._changed()
        self.message = f"loaded {self.file}"

    def save(self) -> None:
        """Write to <fleet_dir>/<name>.yaml; an existing file needs a second press."""
        if self.fleet is None:
            return
        if not re.fullmatch(r"[A-Za-z0-9_-]{1,40}", self.fleet.name):
            self.message = "to save, the name may only use letters, digits, - and _"
            return
        path = self.fleet_dir / f"{self.fleet.name}.yaml"
        if path.exists() and self._confirm_save != path:
            self._confirm_save = path
            self.message = f"{path.name} exists: Save again to overwrite it (comments in it are lost)"
            return
        self._confirm_save = None
        try:
            self.fleet_dir.mkdir(parents=True, exist_ok=True)
            save_fleet(self.fleet, path)
        except OSError as e:
            self.message = f"cannot save: {e}"
            return
        self._refresh_files()
        self.file = path.name
        self.message = f"saved {path}"

    def start(self) -> None:
        self.start_requested = self.fleet is not None

    # --- input -----------------------------------------------------------------------------------

    def row(self, key: str) -> Row | None:
        return next((r for r in self.rows() if r.key == key), None)

    def focus_on(self, key: str) -> None:
        self.focus, self._draft = key, None

    def _move_focus(self, direction: int) -> None:
        keys = [r.key for r in self.rows() if r.enabled]
        i = keys.index(self.focus) if self.focus in keys else 0
        self.focus_on(keys[(i + direction) % len(keys)])

    def _step(self, row: Row, direction: int) -> None:
        row.step(direction)
        self._draft = None
        if row.key == "file":
            self.message = ""
        elif row.key != "drone":
            self._changed()

    def click(self, key: str, direction: int = 1) -> None:
        """Mouse click on a row: focus it, and act if it is a choice or a button."""
        self.focus_on(key)
        row = self.row(key)
        if row is None or not row.enabled:
            return
        if row.kind == "choice":
            self._step(row, direction)
        elif row.kind == "button":
            row.press()

    def _edit(self, row: Row, text: str) -> None:
        self._draft = (row.key, text)
        row.set(text)
        self._changed()

    def on_key(self, key: str) -> None:
        """Named keys: tab, up/down, left/right, enter, backspace, delete (clears the field)."""
        key = key.removesuffix(" hold")
        row = self.row(self.focus)
        if key in ("tab", "down arrow", "down"):
            self._move_focus(+1)
        elif key in ("up arrow", "up"):
            self._move_focus(-1)
        elif row is None:
            return
        elif key == "enter" and row.kind == "button":
            if row.enabled:
                row.press()
        elif key == "enter":
            self._move_focus(+1)
        elif key in ("left arrow", "left", "right arrow", "right") and row.kind == "choice":
            self._step(row, -1 if key.startswith("left") else +1)
        elif key == "backspace" and row.kind == "text":
            self._edit(row, row.get()[:-1])
        elif key == "delete" and row.kind == "text":
            self._edit(row, "")

    def on_text(self, char: str) -> None:
        """A typed character, appended to the focused text field."""
        row = self.row(self.focus)
        if row is not None and row.kind == "text" and char.isprintable():
            self._edit(row, row.get() + char)

    # --- map -------------------------------------------------------------------------------------

    def map_data(self) -> dict[str, Any] | None:
        """World-metre geometry for the preview, or None while the fleet is invalid."""
        if self.fleet is None:
            return None
        layout = fleet_layout(self.fleet)
        return {
            "names": [d.name for d in self.fleet.drones],
            "pads": self.fleet.pads,
            "slots": layout.deploy + layout.offsets,
            "outlines": [None if d.role is None else d.role.outline() for d in self.fleet.drones],
            "paths": [None if d.role is None else d.role.path() for d in self.fleet.drones],
            "markers": list(self.fleet.markers),
            "route": np.array([layout.assembly, layout.deploy]),
        }
