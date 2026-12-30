"""The fleet setup form: what a fleet looks like as text fields, and back.

The browser holds the form and sends it here after every edit. `to_fleet` makes a FleetConfig of it, or
raises FleetConfigError with the reason, so all rules stay in `fleet/config.py`. A field holds the same
text as a fleet file would. `markers` and `failures` have one entry per line, a script one step per line.
"""

from __future__ import annotations

from itertools import count
from typing import Any

import numpy as np
import yaml

from dronesim.fleet.config import DEFAULT_MIN_DISTANCE, NO_FORMATION, FleetConfig, fleet_from_dict, fleet_to_dict
from dronesim.fleet.coordinator import Layout
from dronesim.fleet.formations import FORMATIONS
from dronesim.fleet.roles import ROLES, FleetConfigError

PAD_GRID = 3.0          # m between the pads given to newly added drones
MAX_DRONES = 999        # only guards against typing slips; fleet files have no limit
NO_ROLE = "none"

FORMATION_FIELDS = ("spacing", "altitude", "heading", "speed", "layer_spacing")
PLAIN_FIELDS = ("min_distance", "radio_range", "camera_fov", "time_limit", "physics_hz", "firmware_hz")
ENVIRONMENT_FIELDS = ("wind", "gusts", "altitude")
STEP_EXAMPLES = {
    "goto": "goto: [0, 30, 10]", "hover": "hover: 5", "yaw": "yaw: 90",
    "circle": "circle: {center: [0, 30], radius: 6, laps: 1}", "flip": "flip: roll",
    "survey": "survey: {area: [[-15, 30], [15, 50]], lane: 8}", "search": "search: {center: [0, 40], radius: 20, expected: 1}",
    "track": "track: {center: [0, 40], radius: 20, duration: 30}",
    "patrol": "patrol: {perimeter: [[-20, 25], [20, 25], [20, 55], [-20, 55]]}",
    "relay": "relay: {position: [0, 20], duration: 30}",
}


def default_fleet() -> FleetConfig:
    return fleet_from_dict({
        "name": "my_fleet",
        "deploy_at": [0, 40],
        "drones": [{"name": "D1", "pad": [0, 0], "role": "survey"}, {"name": "D2", "pad": [3, 0], "role": "patrol"},
                   {"name": "D3", "pad": [0, 3], "role": "relay"}],
    })


# --- values <-> text -------------------------------------------------------------------------------

def _plain(value):
    """10.0 -> 10, also inside lists and dicts."""
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    if isinstance(value, dict):
        return {k: _plain(v) for k, v in value.items()}
    return int(value) if isinstance(value, float) and value.is_integer() else value


def _flow(value) -> str:
    return yaml.safe_dump(_plain(value), default_flow_style=True, width=10_000, sort_keys=False).removesuffix("...\n").strip()


def to_text(value) -> str:
    """A value as the user edits it: '1, 2' rather than '[1, 2]'."""
    if value is None:
        return ""
    text = _flow(value) if isinstance(value, (list, tuple, dict)) else str(_plain(value))
    nested = isinstance(value, (list, tuple)) and any(isinstance(v, (list, tuple)) for v in value)
    return text[1:-1] if isinstance(value, (list, tuple)) and not nested else text


def from_text(text: str, is_list: bool = False) -> Any:
    """Text that can't be read is returned as it is, and validation then explains what was expected."""
    text = text.strip()
    if not text:
        return None
    try:
        return yaml.safe_load(f"[{text}]" if is_list and not text.startswith("[") else text)
    except (yaml.YAMLError, ValueError, RecursionError):    # ValueError: an impossible date such as 2026-13-45
        return text


def _lines(entries: dict) -> str:
    return "\n".join(f"{_flow({key: value})[1:-1]}" for key, value in entries.items())


def _mapping(text: str) -> dict | None:
    try:
        value = yaml.safe_load(text)
    except (yaml.YAMLError, ValueError, RecursionError, TypeError):     # TypeError: a list as a name
        return None
    return value if isinstance(value, dict) else None


def _from_lines(text: str, what: str) -> dict:
    """'name: value' per line, or several on a line with commas between them; or pasted from a fleet file."""
    lines = [_mapping("{" + line + "}") for line in text.splitlines() if line.strip()]
    if None not in lines:
        return {name: value for line in lines for name, value in line.items()}
    if (whole := _mapping(text)) is None:
        raise FleetConfigError(f"{what}: write one 'name: value' per line")
    return whole


def step_text(step) -> str:
    if isinstance(step, dict) and len(step) == 1:
        (kind, params), = step.items()
        return str(kind) if params is None else f"{kind}: {_flow(params)}"
    return _flow(step)


# --- fleet <-> form --------------------------------------------------------------------------------

def _params_to_form(kind: str, params: dict) -> dict[str, str]:
    return {name: "\n".join(map(step_text, value)) if (kind, name) == ("script", "steps") else to_text(value)
            for name, value in params.items()}


def to_form(fleet: FleetConfig) -> dict:
    data = fleet_to_dict(fleet)
    formation, environment = data["formation"], data.get("environment", {})
    form = {"name": data["name"], "formation": formation["type"], "deploy_at": to_text(data.get("deploy_at")),
            "markers": _lines(data.get("markers", {})), "failures": _lines(data.get("failures", {}))}
    form |= {f"formation.{key}": to_text(formation[key]) for key in FORMATION_FIELDS}
    form |= {f"environment.{key}": to_text(environment.get(key)) for key in ENVIRONMENT_FIELDS}
    form |= {key: to_text(data.get(key)) for key in PLAIN_FIELDS}
    form["drones"] = []
    for drone in data["drones"]:
        kind, params = next(iter(drone["role"].items())) if "role" in drone else (NO_ROLE, {})
        form["drones"].append({"name": drone["name"], "pad": to_text(drone["pad"]), "role": kind,
                               "params": _params_to_form(kind, params)})
    return form


def _text(holder: Any, key: str) -> str:
    value = holder.get(key, "") if isinstance(holder, dict) else ""
    if not isinstance(value, str):
        raise FleetConfigError(f"{key} must be text")
    return value


def _role(drone: dict) -> dict | None:
    kind, given = _text(drone, "role"), drone.get("params")
    if kind in ("", NO_ROLE):
        return None
    defaults = ROLES[kind].defaults if kind in ROLES else {}
    params: dict[str, Any] = {}
    for name in given if isinstance(given, dict) else {}:
        text = _text(given, name)
        if (kind, name) == ("script", "steps"):
            params[name] = [_step(line) for line in text.splitlines() if line.strip()]
        elif text.strip() or defaults.get(name) is not None:     # an empty optional setting is left out
            params[name] = from_text(text, isinstance(defaults.get(name), list) or name == "target" and "," in text)
    return {kind: params}


def _step(line: str):
    step = from_text(line)
    return {step: None} if isinstance(step, str) else step


def to_fleet(form: Any) -> FleetConfig:
    """Raises FleetConfigError if the form does not describe a fleet that can fly."""
    if not isinstance(form, dict) or not isinstance(form.get("drones"), list):
        raise FleetConfigError("the form needs a list of drones")
    if len(form["drones"]) > MAX_DRONES:
        raise FleetConfigError(f"at most {MAX_DRONES} drones can be set up here; a fleet file has no limit")
    data: dict[str, Any] = {"name": _text(form, "name").strip() or "fleet"}
    data["formation"] = {"type": _text(form, "formation")}
    data["formation"] |= {key: from_text(_text(form, f"formation.{key}")) for key in FORMATION_FIELDS}
    data["environment"] = {key: from_text(_text(form, f"environment.{key}"), key == "wind") for key in ENVIRONMENT_FIELDS
                           if _text(form, f"environment.{key}").strip()}
    data |= {key: from_text(_text(form, key)) for key in PLAIN_FIELDS if _text(form, key).strip()}
    if _text(form, "deploy_at").strip():
        data["deploy_at"] = from_text(_text(form, "deploy_at"), is_list=True)
    data |= {key: _from_lines(_text(form, key), key) for key in ("markers", "failures") if _text(form, key).strip()}
    data["drones"] = []
    for drone in form["drones"]:
        if not isinstance(drone, dict):
            raise FleetConfigError("every drone needs a name, a pad and a role")
        entry = {"name": _text(drone, "name").strip(), "pad": from_text(_text(drone, "pad"), is_list=True)}
        role = _role(drone)
        data["drones"].append(entry if role is None else {**entry, "role": role})
    return fleet_from_dict(data)


def with_drone_count(form: dict, wanted: int) -> dict:
    """The form with drones added at the end, each on a free pad, or taken away there."""
    if not isinstance(form, dict) or not isinstance(form.get("drones"), list):
        raise FleetConfigError("the form needs a list of drones")
    if not isinstance(wanted, int) or not 1 <= wanted <= MAX_DRONES:
        raise FleetConfigError(f"the number of drones must be from 1 to {MAX_DRONES}")
    drones = list(form["drones"][:wanted])
    pads = [pad for d in drones if isinstance(pad := from_text(_text(d, "pad"), is_list=True), list) and len(pad) == 2
            and all(isinstance(v, (int, float)) for v in pad)]
    gap = from_text(_text(form, "min_distance"))
    grid = max(PAD_GRID, gap + 1.0) if isinstance(gap, (int, float)) and gap <= 20 else PAD_GRID
    names = {_text(d, "name") for d in drones}
    while len(drones) < wanted:
        pads.append(_free_pad(pads, grid))
        names.add(name := next(f"D{i}" for i in count(1) if f"D{i}" not in names))
        drones.append({"name": name, "pad": to_text(pads[-1]), "role": NO_ROLE, "params": {}})
    return {**form, "drones": drones}


def _free_pad(taken: list[list[float]], grid: float) -> list[float]:
    """First spot that is clear of every pad, on a grid that stays roughly square."""
    width = max(4, int(np.ceil(np.sqrt(len(taken) + 1))))
    pads = np.array(taken, dtype=float).reshape(-1, 2)
    for k in count():
        spot = [grid * (k % width), grid * (k // width)]
        if (np.hypot(*(pads - spot).T) >= grid - 1e-9).all():
            return spot


def choices() -> dict:
    """What the form offers, with the starting values of each role."""
    return {"formations": [*FORMATIONS, NO_FORMATION], "no_formation": NO_FORMATION,
            "default_min_distance": to_text(DEFAULT_MIN_DISTANCE), "steps": STEP_EXAMPLES,
            "roles": {NO_ROLE: {}} | {kind: _params_to_form(kind, role.defaults) for kind, role in ROLES.items()}}


def map_data(fleet: FleetConfig, layout: Layout) -> dict:
    """World-metre geometry for the map next to the form."""
    def points(a) -> list:
        return np.round(np.asarray(a, dtype=float), 2).tolist()
    return {
        "drones": [{"name": d.name, "pad": points(d.pad), "slot": points(slot),
                    "outline": None if d.role is None else points(d.role.outline()),
                    "path": None if d.role is None else points(d.role.path())}
                   for d, slot in zip(fleet.drones, layout.deploy + layout.offsets)],
        "markers": [{"name": m.name, "path": points(m.path), "hides": points(m.hides)} for m in fleet.markers],
        "route": points([layout.assembly, layout.deploy]),
    }
