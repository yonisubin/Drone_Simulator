"""Fleet files (`fleets/*.yaml`): formation, drones and roles, validated before anything flies."""

from __future__ import annotations

import re
from dataclasses import dataclass, field, fields, replace
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from dronesim.control.mission import ENV_KEYS
from dronesim.fleet.avoidance import HORIZON, MARGIN
from dronesim.fleet.formations import FORMATIONS
from dronesim.fleet.roles import (
    MAX_EXTENT,
    MAX_HEIGHT,
    MAX_SPEED,
    MIN_SPEED,
    FleetConfigError,
    Relay,
    Role,
    RoleContext,
    Script,
    Track,
    make_role,
    number,
    point,
    points,
)
from dronesim.physics.payload import Marker, footprint_radius

SMALL_FLEET = 8          # up to this many drones are drawn in full detail and get a CSV each
MIN_SPACING = 2.0        # m, between formation slots and between pads
MIN_LAYER_SPACING = 1.5  # m, between the altitude layers used while the formation is split
NO_FORMATION = "none"     # formation type: every drone flies on its own from take-off to landing
DEFAULT_MIN_DISTANCE = 2.0  # m, when drones have to avoid each other and the file doesn't say
MAX_MARKER_SPEED = 3.0   # m/s; a drone needs some speed left to catch up
PATIENCE = 60.0          # s added to the timeouts of drones that may have to give way


@dataclass(frozen=True)
class FormationConfig:
    type: str = "wedge"
    spacing: float = 4.0         # m between neighbouring slots
    altitude: float = 10.0       # m; also the lowest working layer
    heading: float = 90.0        # deg the formation faces, 0 = east, 90 = north
    speed: float = 3.0           # m/s in formation
    layer_spacing: float = 2.0   # m between the drones' working altitudes

    def __post_init__(self) -> None:
        if self.type not in (*FORMATIONS, NO_FORMATION):
            raise FleetConfigError(f"unknown formation '{self.type}' (known: {', '.join([*FORMATIONS, NO_FORMATION])})")
        number(self.spacing, "formation spacing", MIN_SPACING, 50.0)
        number(self.altitude, "formation altitude", 3.0, MAX_HEIGHT)
        number(self.heading, "formation heading", -360.0, 360.0)
        number(self.speed, "formation speed", MIN_SPEED, MAX_SPEED)
        number(self.layer_spacing, "layer_spacing", MIN_LAYER_SPACING, 20.0)


@dataclass(frozen=True)
class DroneSpec:
    name: str
    pad: tuple[float, float]
    role: Role | None = None     # None = stay in formation slot while the others work

    def __post_init__(self) -> None:
        if not re.fullmatch(r"[A-Za-z0-9_-]{1,16}", str(self.name)):  # also used in file names
            raise FleetConfigError(f"drone name {self.name!r}: use 1-16 letters, digits, - or _")


@dataclass(frozen=True)
class FleetConfig:
    name: str
    formation: FormationConfig
    drones: tuple[DroneSpec, ...]
    deploy_at: tuple[float, float] | None = None   # None = deploy over the pads
    environment: dict[str, Any] = field(default_factory=dict)
    markers: tuple[Marker, ...] = ()
    failures: dict[str, float] = field(default_factory=dict)  # drone name -> s at which its motors fail; also
    #                                     random: how many more fail at random times, seed: which ones and when
    min_distance: float | None = None   # m the drones keep by avoiding each other while they work;
    #                                     None = rely on the altitude layers (not possible without a
    #                                     formation or with scripts: then it becomes the default)
    radio_range: float = 60.0       # m
    camera_fov: float = 60.0        # deg, full cone angle of the downward camera
    time_limit: float | None = None  # s of sim time; None = generous, and longer for tall stacks of layers
    physics_hz: int = 500
    firmware_hz: int = 250

    def __post_init__(self) -> None:
        n = len(self.drones)
        if n < 1:
            raise FleetConfigError("a fleet needs at least one drone")
        names = [d.name for d in self.drones]
        if len(set(names)) != n:
            raise FleetConfigError("drone names must be unique")
        pads = np.array([d.pad for d in self.drones])
        scripted = any(isinstance(d.role, Script) for d in self.drones)
        if self.min_distance is None and (scripted or not self.has_formation):
            object.__setattr__(self, "min_distance", DEFAULT_MIN_DISTANCE)
        number(self.radio_range, "radio_range", 1.0)
        apart = MIN_SPACING
        if self.min_distance is not None:
            number(self.min_distance, "min_distance", 1.0, 20.0)
            apart = max(MIN_SPACING, self.min_distance + MARGIN)
            if self.has_formation and self.formation.spacing < apart:
                raise FleetConfigError(f"formation spacing must be at least {apart:g} m for a min_distance of "
                                       f"{self.min_distance:g} m")
            needed = apart + 2 * MAX_SPEED * HORIZON    # two drones closing in at full speed
            if self.radio_range < needed:
                raise FleetConfigError(f"radio_range must be at least {needed:g} m: drones avoid each other by radio")
        for i in range(1, n):
            close = np.nonzero(np.linalg.norm(pads[:i] - pads[i], axis=1) < apart - 1e-9)[0]
            if len(close):
                raise FleetConfigError(f"pads of {names[close[0]]} and {names[i]} are closer than {apart:g} m")
        unknown = set(self.environment) - ENV_KEYS
        if unknown:
            raise FleetConfigError(f"unknown environment keys {sorted(unknown)} (known: {sorted(ENV_KEYS)})")
        wind = self.environment.get("wind", [0, 0, 0])
        if not isinstance(wind, (list, tuple)) or len(wind) != 3:
            raise FleetConfigError("environment wind must be [east, north, up] in m/s")
        for v in wind:
            number(v, "environment wind", -20.0, 20.0)
        number(self.environment.get("gusts", 0.0), "environment gusts", 0.0, 10.0)
        number(self.environment.get("altitude", 0.0), "environment altitude", -500.0, 6000.0)
        number(self.camera_fov, "camera_fov", 5.0, 150.0)
        if self.time_limit is not None:
            number(self.time_limit, "time_limit", 1.0)
        for hz in (self.physics_hz, self.firmware_hz):
            number(hz, "loop rate", 100, 2000)
        if self.physics_hz % self.firmware_hz:
            raise FleetConfigError("firmware_hz must evenly divide physics_hz")
        self._check_failures(names)
        known = {m.name for m in self.markers}
        for i, d in enumerate(self.drones):
            tasks = [item for _, item in d.role.items] if isinstance(d.role, Script) else [d.role]
            trackers = [task for task in tasks if isinstance(task, Track)]
            missing = [name for task in trackers for name in task.targets if name not in known]
            if trackers and (missing or not known):
                raise FleetConfigError(f"{d.name} has nothing to track: no marker "
                                       + (f"called {missing[0]}" if known else "is defined"))
            if trackers:
                try:
                    d.role.steps(self.role_context(i))      # refuses circles that the camera can't see across
                except FleetConfigError as e:
                    raise FleetConfigError(f"{d.name}: {e}") from None
        # A relay without a duration waits for the working drones, so there must be some.
        working = [d for d in self.drones if d.role is not None and not isinstance(d.role, Relay)]
        endless = [d.name for d in self.drones if isinstance(d.role, Relay) and not d.role.duration]
        if endless and not working:
            raise FleetConfigError(f"relay {endless[0]} needs a duration: no other drone has a task to wait for")

    def _check_failures(self, names: list[str]) -> None:
        for name, value in self.failures.items():
            if name in ("random", "seed"):
                if name in names:
                    raise FleetConfigError(f"failures: rename drone {name}, that word has a meaning here")
                if number(value, f"failures {name}", 0, 1e9) % 1:
                    raise FleetConfigError(f"failures {name} must be a whole number")
            elif name not in names:
                raise FleetConfigError(f"failures: there is no drone {name}")
            else:
                number(value, f"failure time of {name}", 0.0)
        spare = len(self._can_fail)
        if self.failures.get("random", 0) > spare:
            raise FleetConfigError(f"failures: only {spare} drones are left to fail at random")

    @property
    def _can_fail(self) -> list[int]:
        """Drones that fly and have no failure planned by name."""
        return [i for i, d in enumerate(self.drones)
                if d.name not in self.failures and (self.has_formation or d.role is not None)]

    @property
    def failure_times(self) -> dict[int, float]:
        """Drone index -> s at which its motors fail. The same every time for the same fleet."""
        times = {i: float(self.failures[d.name]) for i, d in enumerate(self.drones) if d.name in self.failures}
        rng = np.random.default_rng(int(self.failures.get("seed", 0)))
        chosen = rng.permutation(self._can_fail)[:int(self.failures.get("random", 0))]
        return times | {int(i): float(rng.uniform(*self._working_time(i))) for i in chosen}

    def _working_time(self, i: int) -> tuple[float, float]:
        """Roughly when drone i begins and ends its task, s. Waiting and relaying last as long as the longest task."""
        climb_rate, f, role = 2.0, self.formation, self.drones[i].role
        begin, start = 2.0 + float(self.layers[i]) / climb_rate, self.pads[i]
        if self.has_formation and self.deploy_at is not None:
            start = np.array(self.deploy_at)
            begin += float(np.linalg.norm(start - self.pads.mean(axis=0))) / f.speed
        paths = [d.role.path() for d in self.drones if d.role is not None]
        if role is not None and not isinstance(role, Relay):
            paths = [role.path()]
        lengths = [np.linalg.norm(np.diff(np.vstack([start, p]), axis=0), axis=1).sum() for p in paths]
        return begin, begin + float(max(lengths, default=0.0)) / f.speed

    @property
    def pads(self) -> np.ndarray:
        return np.array([d.pad for d in self.drones], dtype=float)

    @property
    def has_formation(self) -> bool:
        return self.formation.type != NO_FORMATION

    @property
    def layers(self) -> np.ndarray:
        """Working altitude of each drone, m. Without a formation they share one and avoid each other."""
        if not self.has_formation:
            return np.full(len(self.drones), self.formation.altitude)
        return self.formation.altitude + self.formation.layer_spacing * np.arange(len(self.drones))

    @property
    def max_time(self) -> float:
        """s of sim time after which a flight is given up."""
        # The highest drone climbs to its layer three times and comes down three times.
        if self.time_limit is not None:
            return self.time_limit
        longest = max(self._task_time(d.role) for d in self.drones)     # a lost drone's task may be flown again
        return 600.0 + 3.0 * float(self.layers[-1]) + (1 + len(self.failure_times)) * longest

    def working_altitude(self, i: int) -> float:
        """m at which drone i's role is flown, by whoever flies it."""
        role = self.drones[i].role
        return role.altitude if isinstance(role, Script) and role.altitude is not None else float(self.layers[i])

    def role_context(self, i: int, **changes) -> RoleContext:
        """What role i needs to build its steps; without changes, only good for looking at them."""
        view = footprint_radius(1.0, self.camera_fov)
        ctx = RoleContext(np.asarray, self.working_altitude(i), self.formation.heading, lambda: True, PATIENCE,
                          view=view, may_climb=not self.has_formation)
        return replace(ctx, **changes)

    def _task_time(self, role: Role | None) -> float:
        """s after which every step of the task would have timed out."""
        if role is None:
            return 0.0
        ctx = self.role_context(0)
        total = sum(step.timeout for step in role.steps(ctx))
        return total if np.isfinite(total) else 0.0     # an open-ended relay stops with the others


def _known(data, cls, what: str) -> dict:
    if not isinstance(data, dict):
        raise FleetConfigError(f"{what} must be 'key: value' pairs, got {data!r}")
    unknown = set(data) - {f.name for f in fields(cls)}
    if unknown:
        raise FleetConfigError(f"{what}: unknown {sorted(unknown)}")
    return dict(data)


def _drone(data, index: int) -> DroneSpec:
    what = f"drone {index + 1}"
    d = _known(data, DroneSpec, what)
    if "pad" not in d:
        raise FleetConfigError(f"{what}: missing 'pad'")
    try:
        return DroneSpec(str(d.get("name", f"D{index + 1}")), tuple(point(d["pad"], "pad").tolist()),
                         make_role(d.get("role")))
    except FleetConfigError as e:
        raise FleetConfigError(f"{what}: {e}") from None


def _marker(name: str, value) -> Marker:
    """[x, y], or {path: [[x, y], ...], speed: m/s, ...} for one that walks."""
    what = f"marker {name}"
    if not isinstance(value, dict):
        return Marker(name, (tuple(point(value, what).tolist()),))
    known = [f.name for f in fields(Marker) if f.name != "name"]
    if set(value) - set(known) or "path" not in value:
        raise FleetConfigError(f"{what} must be [x, y] or {{path: [[x, y], ...], speed: m/s}} "
                               f"(known: {', '.join(known)})")
    path = points(value["path"], f"{what} path", 2)
    if (np.linalg.norm(np.diff(path, axis=0), axis=1) < 0.1).any():
        raise FleetConfigError(f"{what} path: two points in a row are the same")
    speed = number(value.get("speed", 1.0), f"{what} speed", 0.1, MAX_MARKER_SPEED)
    vary = number(value.get("vary", 0.0), f"{what} vary", 0.0, 0.9)
    if speed * (1.0 + vary) > MAX_MARKER_SPEED:
        raise FleetConfigError(f"{what} would get faster than {MAX_MARKER_SPEED:g} m/s: lower speed or vary")
    pause = number(value.get("pause", 0.0), f"{what} pause", 0.0, 600.0)
    notices = number(value.get("notices", 0.0), f"{what} notices", 0.0, MAX_EXTENT)
    hides = points(value.get("hides", []), f"{what} hides", 0)
    if not notices and ("runs" in value or len(hides)):
        raise FleetConfigError(f"{what} never runs or hides: set notices, the distance at which it notices a drone")
    runs = number(value.get("runs", min(2.0 * speed, MAX_MARKER_SPEED)), f"{what} runs", 0.1, MAX_MARKER_SPEED)
    return Marker(name, tuple(map(tuple, path.tolist())), speed, vary, pause, notices, runs if notices else 0.0,
                  tuple(map(tuple, hides.tolist())))


def fleet_from_dict(data: dict, default_name: str = "fleet") -> FleetConfig:
    d = _known(data, FleetConfig, "fleet file")
    if not isinstance(d.get("drones"), list):
        raise FleetConfigError("fleet file needs a 'drones' list")
    d["name"] = str(d.get("name", default_name))
    d["formation"] = FormationConfig(**_known(d.get("formation") or {}, FormationConfig, "formation"))
    d["drones"] = tuple(_drone(x, i) for i, x in enumerate(d["drones"]))
    if d.get("deploy_at") is not None:
        d["deploy_at"] = tuple(point(d["deploy_at"], "deploy_at").tolist())
    environment = d.get("environment") or {}
    if not isinstance(environment, dict):
        raise FleetConfigError("environment must be 'key: value' pairs")
    d["environment"] = environment
    markers = d.get("markers") or {}
    if not isinstance(markers, dict):
        raise FleetConfigError("markers must be 'name: [x, y]' pairs")
    d["markers"] = tuple(_marker(str(k), v) for k, v in markers.items())
    failures = d.get("failures") or {}
    if not isinstance(failures, dict):
        raise FleetConfigError("failures must be 'drone name: seconds' pairs")
    d["failures"] = {str(k): v for k, v in failures.items()}
    return FleetConfig(**d)


def _marker_to_dict(m: Marker) -> dict[str, Any]:
    out = {"path": [list(p) for p in m.path], "speed": m.speed}
    out |= {key: getattr(m, key) for key in ("vary", "pause", "notices", "runs") if getattr(m, key)}
    return out | ({"hides": [list(p) for p in m.hides]} if m.hides else {})


def fleet_to_dict(fleet: FleetConfig) -> dict:
    """Inverse of fleet_from_dict, using only plain YAML types."""
    out: dict[str, Any] = {"name": fleet.name}
    if fleet.environment:
        out["environment"] = {k: list(v) if k == "wind" else v for k, v in fleet.environment.items()}
    out["formation"] = {f.name: getattr(fleet.formation, f.name) for f in fields(FormationConfig)}
    if fleet.deploy_at is not None:
        out["deploy_at"] = list(fleet.deploy_at)
    if fleet.markers:
        out["markers"] = {m.name: _marker_to_dict(m) if m.speed else list(m.path[0]) for m in fleet.markers}
    if fleet.failures:
        out["failures"] = dict(fleet.failures)
    for key in ("min_distance", "radio_range", "camera_fov", "time_limit", "physics_hz", "firmware_hz"):
        if getattr(fleet, key) is not None:
            out[key] = getattr(fleet, key)
    out["drones"] = []
    for d in fleet.drones:
        entry: dict[str, Any] = {"name": d.name, "pad": list(d.pad)}
        if d.role is not None:
            entry["role"] = {d.role.kind: dict(d.role.params)}
        out["drones"].append(entry)
    return out


def load_fleet(path: str | Path) -> FleetConfig:
    path = Path(path)
    with open(path, encoding="utf-8") as f:
        try:
            data = yaml.safe_load(f)
        except (yaml.YAMLError, ValueError) as e:   # ValueError: an impossible date such as 2026-13-45
            raise FleetConfigError(f"not valid YAML: {e}") from None
    return fleet_from_dict(data or {}, path.stem)


def save_fleet(fleet: FleetConfig, path: str | Path) -> None:
    with open(path, "w", encoding="utf-8") as f:
        yaml.safe_dump(fleet_to_dict(fleet), f, sort_keys=False, default_flow_style=None)
