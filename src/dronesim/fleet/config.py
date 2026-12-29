"""Fleet files (`fleets/*.yaml`): formation, drones and roles, validated before anything flies."""

from __future__ import annotations

import re
from dataclasses import dataclass, field, fields
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from dronesim.control.mission import ENV_KEYS
from dronesim.fleet.avoidance import HORIZON, MARGIN
from dronesim.fleet.formations import FORMATIONS
from dronesim.fleet.roles import (
    MAX_SPEED,
    MAX_HEIGHT,
    MIN_SPEED,
    FleetConfigError,
    Relay,
    Role,
    RoleContext,
    Script,
    make_role,
    number,
    point,
)

SMALL_FLEET = 8          # up to this many drones are drawn in full detail and get a CSV each
MIN_SPACING = 2.0        # m, between formation slots and between pads
MIN_LAYER_SPACING = 1.5  # m, between the altitude layers used while the formation is split
NO_FORMATION = "none"     # formation type: every drone flies on its own from take-off to landing
DEFAULT_MIN_DISTANCE = 2.0  # m, when drones have to avoid each other and the file doesn't say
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
    markers: tuple[tuple[str, tuple[float, float]], ...] = ()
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
        # A relay without a duration waits for the working drones, so there must be some.
        working = [d for d in self.drones if d.role is not None and not isinstance(d.role, Relay)]
        endless = [d.name for d in self.drones if isinstance(d.role, Relay) and not d.role.duration]
        if endless and not working:
            raise FleetConfigError(f"relay {endless[0]} needs a duration: no other drone has a task to wait for")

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
        return 600.0 + 3.0 * float(self.layers[-1]) + max(self._task_time(d.role) for d in self.drones)

    def _task_time(self, role: Role | None) -> float:
        """s after which every step of the task would have timed out."""
        if role is None:
            return 0.0
        ctx = RoleContext(np.asarray, self.formation.altitude, 0.0, lambda: True, PATIENCE)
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
    d["markers"] = tuple((str(k), tuple(point(v, f"marker {k}").tolist())) for k, v in markers.items())
    return FleetConfig(**d)


def fleet_to_dict(fleet: FleetConfig) -> dict:
    """Inverse of fleet_from_dict, using only plain YAML types."""
    out: dict[str, Any] = {"name": fleet.name}
    if fleet.environment:
        out["environment"] = {k: list(v) if k == "wind" else v for k, v in fleet.environment.items()}
    out["formation"] = {f.name: getattr(fleet.formation, f.name) for f in fields(FormationConfig)}
    if fleet.deploy_at is not None:
        out["deploy_at"] = list(fleet.deploy_at)
    if fleet.markers:
        out["markers"] = {name: list(p) for name, p in fleet.markers}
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
