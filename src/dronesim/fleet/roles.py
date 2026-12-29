"""What each drone does once the formation has deployed.

A role turns its parameters into mission steps and keeps score of its own task. To add one,
subclass `Role`, set `kind` and `defaults`, and add it to `ROLES`: the config loader and the
setup screen pick it up from there.

Positions are world metres (x = east, y = north). Each drone works at its own altitude layer.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

import numpy as np

from dronesim.control.mission import Goto, Step

WAYPOINT_RADIUS = 0.6   # m, how close counts as "reached" while working
MAX_EXTENT = 200.0      # m, largest side or radius of a work area
MIN_SPEED, MAX_SPEED = 0.5, 4.0  # m/s; the top leaves margin below the flight controller's limit


class FleetConfigError(ValueError):
    pass


def number(value, what: str, low: float = -np.inf, high: float = np.inf) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value):
        raise FleetConfigError(f"{what} must be a number, got {value!r}")
    if not low <= value <= high:
        raise FleetConfigError(f"{what} must be between {low:g} and {high:g}, got {value:g}")
    return float(value)


def point(value, what: str) -> np.ndarray:
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise FleetConfigError(f"{what} must be [x, y], got {value!r}")
    return np.array([number(v, what) for v in value])


def points(value, what: str, at_least: int) -> np.ndarray:
    if not isinstance(value, (list, tuple)) or len(value) < at_least:
        raise FleetConfigError(f"{what} needs at least {at_least} [x, y] points")
    return np.array([point(v, what) for v in value])


@dataclass
class RoleContext:
    """What a role needs from the coordinator to build its steps."""

    to_local: Callable[[Any], np.ndarray]   # world (x, y) -> the drone's home-relative (x, y)
    altitude: float                         # this drone's working altitude, m
    heading: float                          # deg
    others_done: Callable[[], bool]         # every non-relay drone has finished its task


class Role:
    kind = "role"
    defaults: dict[str, Any] = {}

    def __init__(self, **params) -> None:
        unknown = set(params) - set(self.defaults)
        if unknown:
            raise FleetConfigError(f"{self.kind}: unknown {sorted(unknown)} (known: {sorted(self.defaults)})")
        self.params = {**self.defaults, **params}
        try:
            self.setup(**self.params)
        except FleetConfigError as e:
            raise FleetConfigError(f"{self.kind}: {e}") from None
        self.reset()

    def setup(self, **params) -> None:
        """Validate the parameters and store them as attributes."""

    def reset(self) -> None:
        """Forget the progress of the last run."""

    def path(self) -> np.ndarray:
        """World waypoints (n, 2) in flying order."""
        raise NotImplementedError

    def outline(self) -> np.ndarray:
        """Closed or open polyline (n, 2) that shows the work area on a map."""
        return self.path()

    def steps(self, ctx: RoleContext) -> list[Step]:
        return self._legs(ctx, self.path())

    def _legs(self, ctx: RoleContext, path: np.ndarray, cls: type[Goto] = Goto) -> list[Step]:
        lengths = [MAX_EXTENT * 2, *np.linalg.norm(np.diff(path, axis=0), axis=1)]
        return [cls([*ctx.to_local(p), ctx.altitude], speed=self.speed, radius=WAYPOINT_RADIUS,
                    heading=ctx.heading, timeout=20.0 + 2.0 * length / self.speed)
                for p, length in zip(path, lengths)]

    def observe(self, t: float, position: np.ndarray, footprint: float, seen: list[str],
                linked: list[bool]) -> None:
        """Called at 5 Hz while the task runs.

        position: own estimated world position; footprint: camera radius on the ground, m;
        seen: markers in view; linked: for every other active drone, whether it is in radio range.
        """

    def report(self) -> str:
        return ""


class Survey(Role):
    """Fly back-and-forth lanes over a rectangle."""

    kind = "survey"
    defaults = {"area": [[-15, 30], [15, 50]], "lane": 8, "speed": 3}

    def setup(self, area, lane, speed):
        corners = points(area, "area", 2)
        if len(corners) != 2:
            raise FleetConfigError("area must be two opposite corners [[x, y], [x, y]]")
        self.low, self.high = corners.min(axis=0), corners.max(axis=0)
        for side in self.high - self.low:
            number(float(side), "area side", 1.0, MAX_EXTENT)
        self.lane = number(lane, "lane", 1.0, 50.0)
        self.speed = number(speed, "speed", MIN_SPEED, MAX_SPEED)

    def reset(self):
        # 1 m cells, sampled at their centres.
        self.cells = [np.arange(lo + 0.5, hi, 1.0) for lo, hi in zip(self.low, self.high)]
        self.covered = np.zeros((len(self.cells[0]), len(self.cells[1])), dtype=bool)

    def path(self):
        size = self.high - self.low
        along = int(size[1] > size[0])  # lanes run along the longer side: fewer turns
        across = 1 - along
        count = int(np.ceil(size[across] / self.lane))
        out = []
        for k in range(count):
            ends = [self.low[along], self.high[along]]
            for end in ends if k % 2 == 0 else ends[::-1]:
                p = np.zeros(2)
                p[along], p[across] = end, self.low[across] + (k + 0.5) * size[across] / count
                out.append(p)
        return np.array(out)

    def outline(self):
        (x0, y0), (x1, y1) = self.low, self.high
        return np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1], [x0, y0]])

    def observe(self, t, position, footprint, seen, linked):
        dx, dy = self.cells[0][:, None] - position[0], self.cells[1][None, :] - position[1]
        self.covered |= dx * dx + dy * dy <= footprint**2

    @property
    def coverage(self) -> float:
        return float(self.covered.mean())

    def report(self):
        return f"covered {self.coverage * 100:.0f}%"


class _SearchLeg(Goto):
    role: Search

    def update(self, run, dt):
        return self.role.satisfied or super().update(run, dt)


class Search(Role):
    """Expanding square from a centre, looking for stationary markers on the ground.

    expected: stop as soon as this many markers are found; 0 = always fly the whole pattern.
    """

    kind = "search"
    defaults = {"center": [0, 40], "radius": 20, "lane": 8, "speed": 3, "expected": 0}

    def setup(self, center, radius, lane, speed, expected):
        self.center = point(center, "center")
        self.radius = number(radius, "radius", 1.0, MAX_EXTENT)
        self.lane = number(lane, "lane", 1.0, 50.0)
        self.speed = number(speed, "speed", MIN_SPEED, MAX_SPEED)
        self.expected = int(number(expected, "expected", 0))

    def reset(self):
        self.found: dict[str, tuple[float, np.ndarray]] = {}  # marker -> (time, where we were)

    @property
    def satisfied(self) -> bool:
        return 0 < self.expected <= len(self.found)

    def path(self):
        # Legs of 1, 1, 2, 2, 3, 3, ... lanes, turning left each time.
        directions = np.array([[1, 0], [0, 1], [-1, 0], [0, -1]])
        p, out, leg = self.center.copy(), [self.center.copy()], 0
        while np.abs(p - self.center).max() < self.radius:
            p = p + directions[leg % 4] * self.lane * (leg // 2 + 1)
            out.append(p.copy())
            leg += 1
        return np.array(out)

    def steps(self, ctx):
        legs = self._legs(ctx, self.path(), _SearchLeg)
        for leg in legs:
            leg.role = self
        return legs

    def observe(self, t, position, footprint, seen, linked):
        for name in seen:
            self.found.setdefault(name, (t, position[:2].copy()))

    def report(self):
        if not self.found:
            return "found nothing"
        return "found " + ", ".join(f"{name} at t={t:.0f} s near ({p[0]:.0f}, {p[1]:.0f})"
                                    for name, (t, p) in self.found.items())


class Patrol(Role):
    """Fly laps around a perimeter."""

    kind = "patrol"
    defaults = {"perimeter": [[-20, 25], [20, 25], [20, 55], [-20, 55]], "laps": 1, "speed": 3}

    def setup(self, perimeter, laps, speed):
        self.corners = points(perimeter, "perimeter", 3)
        for side in np.ptp(self.corners, axis=0):
            number(float(side), "perimeter side", 1.0, MAX_EXTENT)
        self.laps = int(number(laps, "laps", 1, 50))
        self.speed = number(speed, "speed", MIN_SPEED, MAX_SPEED)

    def reset(self):
        self.reached = 0  # waypoints flown to

    def path(self):
        return np.vstack([np.tile(self.corners, (self.laps, 1)), self.corners[:1]])

    def outline(self):
        return np.vstack([self.corners, self.corners[:1]])

    def steps(self, ctx):
        legs = self._legs(ctx, self.path(), _PatrolLeg)
        for leg in legs:
            leg.role = self
        return legs

    def report(self):
        return f"{max(0, self.reached - 1) // len(self.corners)}/{self.laps} laps"


class _PatrolLeg(Goto):
    role: Patrol

    def update(self, run, dt):
        done = super().update(run, dt)
        if done:
            self.role.reached += 1
        return done


class _HoldUntil(Step):
    kind = "relay"

    def __init__(self, done: Callable[[], bool], duration: float) -> None:
        self.done, self.duration = done, duration
        self.timeout = float("inf")

    def update(self, run, dt):
        return run.step_time >= self.duration if self.duration else self.done()

    def describe(self):
        return f"hold as relay for {self.duration:g} s" if self.duration else "hold as relay"


class Relay(Role):
    """Hold a point as a radio relay; duration 0 = until everyone else has finished."""

    kind = "relay"
    defaults = {"position": [0, 20], "speed": 3, "duration": 0}

    def setup(self, position, speed, duration):
        self.position = point(position, "position")
        self.speed = number(speed, "speed", MIN_SPEED, MAX_SPEED)
        self.duration = number(duration, "duration", 0.0, 3600.0)

    def reset(self):
        self.samples = self.in_range = 0

    def path(self):
        return self.position[None, :]

    def steps(self, ctx):
        return [*super().steps(ctx), _HoldUntil(ctx.others_done, self.duration)]

    def observe(self, t, position, footprint, seen, linked):
        self.samples += len(linked)
        self.in_range += sum(linked)

    def report(self):
        if not self.samples:
            return "no other drones to link"
        return f"drones in radio range {self.in_range / self.samples * 100:.0f}% of the time"


ROLES: dict[str, type[Role]] = {cls.kind: cls for cls in (Survey, Search, Patrol, Relay)}


def make_role(data) -> Role | None:
    """None, 'survey' or {survey: {params}} -> Role."""
    if data is None:
        return None
    if isinstance(data, str):
        data = {data: None}
    if not isinstance(data, dict) or len(data) != 1:
        raise FleetConfigError(f"role must be 'name' or {{name: {{params}}}}, got {data!r}")
    (kind, params), = data.items()
    if kind not in ROLES:
        raise FleetConfigError(f"unknown role '{kind}' (known: {', '.join(ROLES)})")
    if params is not None and not isinstance(params, dict):
        raise FleetConfigError(f"{kind}: parameters must be 'key: value' pairs")
    return ROLES[kind](**(params or {}))
