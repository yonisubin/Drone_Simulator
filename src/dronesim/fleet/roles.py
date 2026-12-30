"""What each drone does once the formation has deployed.

A role turns its parameters into mission steps and keeps score of its own task. To add one,
subclass `Role`, set `kind` and `defaults`, and add it to `ROLES`: the config loader and the
setup screen pick it up from there. `Script` chains places, manoeuvres and the other roles.

A role remembers how far it got, and `steps` only gives what is left to do. So if its drone is lost,
another one can call `steps` again and carry on (after `leave_off` has noted where it stopped).

Positions are world metres (x = east, y = north). Each drone works at its own altitude.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field, replace
from itertools import combinations
from typing import Any

import numpy as np

from dronesim.control.mission import Circle, Flip, Goto, Hover, MissionError, Step, Yaw
from dronesim.firmware.flight_controller import Setpoint

WAYPOINT_RADIUS = 0.6   # m, how close counts as "reached" while working
MAX_EXTENT = 200.0      # m, largest side or radius of a work area
MIN_HEIGHT, MAX_HEIGHT = 3.0, 100.0  # m above the ground
MAX_TURN_ACCEL = 3.0    # m/s^2 on a circle; the flight controller has 4
MIN_SPEED, MAX_SPEED = 0.5, 4.0  # m/s; the top leaves margin below the flight controller's limit
SEARCH_ROUNDS = 3       # times a tracker flies its search pattern before it gives up
MAX_GUESS = 10.0        # s a target that is out of sight is assumed to keep walking as before
LOST_AFTER = 2.0        # s out of sight before the tracker starts looking around
SEEN_NOW = 0.5          # s; a target seen this recently is in view
LOOK_FOR = 20.0         # s spent looking for one of several targets, and then with the others, in turn
MAX_TARGETS = 6         # per drone
VIEW_MARGIN = 1.2       # the camera's view is this much wider than it has to be
STILL_SPEED, STILL_FOR = 0.3, 3.0   # m/s and s: a target slower than this for so long stands still
CIRCLE_ACCEL = 1.5      # m/s^2 towards the middle while circling targets
SIGHTING_GAIN, SIGHTING_SPEED_GAIN = 0.5, 0.1   # how far a new sighting corrects the target's place and speed


class FleetConfigError(ValueError):
    pass


def number(value, what: str, low: float = -np.inf, high: float = np.inf) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not abs(value) < 1e12:
        raise FleetConfigError(f"{what} must be a sensible number, got {value!r}")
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
    patience: float = 0.0                   # s added to timeouts, for giving way to other drones
    view: float = 1.0                       # radius in view of the camera per metre of height
    may_climb: bool = True                  # a role may leave its altitude; not in formations, which rely on layers
    clear: Callable[[], bool] = lambda: True    # nobody is close enough to be bothered by a flip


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
        self.leg = 0            # index in `path` of the waypoint being flown to
        self.reached = 0        # waypoints flown to
        self.left_at: np.ndarray | None = None  # world (x, y) where a drone broke off, until another gets there

    satisfied = False           # nothing left to do, wherever the drone is on its path

    def leave_off(self, position: np.ndarray) -> None:
        """The drone at this world (x, y) stops working on the role; another may carry on from there."""
        if self.leg > 0 and self.left_at is None:
            self.left_at = np.array(position, dtype=float)

    def path_left(self) -> np.ndarray:
        """The world waypoints still to be flown to."""
        rest = self.path()[self.leg:]
        return rest if self.left_at is None else np.vstack([self.left_at, rest])

    def time_left(self) -> float:
        """About how long the rest takes once a drone is there, s."""
        return 0.0 if self.satisfied else _length(self.path_left()) / self.speed

    def path(self) -> np.ndarray:
        """World waypoints (n, 2) in flying order."""
        raise NotImplementedError

    def outline(self) -> np.ndarray:
        """Closed or open polyline (n, 2) that shows the work area on a map."""
        return self.path()

    def steps(self, ctx: RoleContext) -> list[Step]:
        """What is left to do. All of it, before the first flight."""
        if self.satisfied:
            return []
        path = self.path_left()
        lengths = [MAX_EXTENT * 2, *np.linalg.norm(np.diff(path, axis=0), axis=1)]
        first = self.leg - (self.left_at is not None)
        return [_Leg(self, None if first + k < self.leg else first + k, [*ctx.to_local(p), ctx.altitude],
                     speed=self.speed, radius=WAYPOINT_RADIUS, heading=ctx.heading,
                     timeout=ctx.patience + 20.0 + 2.0 * length / self.speed)
                for k, (p, length) in enumerate(zip(path, lengths))]

    def observe(self, t: float, position: np.ndarray, footprint: float, seen: dict[str, np.ndarray],
                linked: list[bool]) -> None:
        """Called at 5 Hz while the task runs.

        position: own estimated world position; footprint: camera radius on the ground, m;
        seen: markers in view and how far (east, north) of the drone they are; linked: for every other active drone, whether it is in radio range.
        """

    def report(self) -> str:
        return ""


def _length(path: np.ndarray) -> float:
    return float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())


class _Leg(Goto):
    """Flies to one waypoint of a role. number: its index in the path, None for the way back to where
    another drone broke off."""

    def __init__(self, role: Role, number: int | None, *args, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self.role, self.number = role, number

    def start(self, run):
        super().start(run)
        if self.number is not None:
            self.role.leg, self.role.left_at = self.number, None

    def update(self, run, dt):
        if self.role.satisfied:
            return True
        done = super().update(run, dt)
        if done and self.number is not None:
            self.role.reached += 1
        return done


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
        super().reset()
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


class Search(Role):
    """Expanding square from a centre, looking for markers on the ground.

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
        super().reset()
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

    def observe(self, t, position, footprint, seen, linked):
        for name in seen:
            self.found.setdefault(name, (t, position[:2].copy()))

    def report(self):
        if not self.found:
            return "found nothing"
        return "found " + ", ".join(f"{name} at t={t:.0f} s near ({p[0]:.0f}, {p[1]:.0f})"
                                    for name, (t, p) in self.found.items())


@dataclass
class _Sighted:
    """What the drones know about one target."""

    at: np.ndarray          # world (x, y)
    seen_at: float          # s
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(2))

    def expected(self, t: float) -> np.ndarray:
        """Where it should be by now, if it walks on for a while."""
        return self.at + self.velocity * min(t - self.seen_at, MAX_GUESS)


class Track(Search):
    """Find one or more markers, then stay as close as possible to all of them while they move.

    target: a name, several names, or None = the first marker seen.
    duration: s of having them in view, averaged over the targets.
    circle: radius, m, of the circle flown around targets that stand still; 0 = stay above them.
    ceiling: height, m, up to which the drone climbs to see all its targets at once.

    With several targets the drone stays where the farthest one is as near as possible: in the middle of
    two. If even from the ceiling they don't fit into one view, it flies back and forth between them. A
    target that is out of sight is looked for where it should be by now, in a widening spiral.
    """

    kind = "track"
    defaults = {"target": None, "center": [0, 40], "radius": 20, "lane": 8, "speed": 3, "duration": 30,
                "circle": 0, "ceiling": 30}

    def setup(self, target, center, radius, lane, speed, duration, circle, ceiling):
        super().setup(center, radius, lane, speed, expected=1)
        names = [] if target is None else target if isinstance(target, (list, tuple)) else str(target).split(",")
        self.targets = tuple(str(name).strip() for name in names)
        if len(set(self.targets)) < len(self.targets) or len(self.targets) > MAX_TARGETS:
            raise FleetConfigError(f"target must be up to {MAX_TARGETS} different names")
        self.duration = number(duration, "duration", 1.0, 3600.0)
        self.circle = number(circle, "circle", 0.0, MAX_EXTENT)
        self.ceiling = number(ceiling, "ceiling", MIN_HEIGHT, MAX_HEIGHT)

    def reset(self):
        super().reset()
        self.known: dict[str, _Sighted] = {}
        self.followed = 0.0                     # s
        self.following = False                  # a drone is on it now
        self._distances: list[float] = []       # between drone and targets in view, seen from above
        self._in_view: list[int] = []           # how many targets were in view at once
        self._observed = -np.inf

    @property
    def satisfied(self) -> bool:
        return len(self.known) >= max(1, len(self.targets))

    @property
    def names(self) -> str:
        return " and ".join(name for name in self.targets or self.known if name in self.known)

    def path(self):
        return np.tile(super().path(), (SEARCH_ROUNDS, 1))

    def path_left(self):
        if not self.satisfied:
            return super().path_left()
        return _middle([target.at for target in self.known.values()])[0][None, :]

    def time_left(self):
        return super().time_left() + self.duration - self.followed

    def steps(self, ctx):
        return [*super().steps(ctx), _Follow(self, ctx)]

    def leave_off(self, position):
        super().leave_off(position)
        self.following = False

    def sighting(self, t: float, name: str, position: np.ndarray) -> None:
        """Somebody sees a marker at this world (x, y)."""
        if name not in self.targets and (self.targets or (self.known and name not in self.known)):
            return
        target = self.known.get(name)
        if target is None:
            self.known[name] = _Sighted(position.copy(), t)
            return
        gap = t - target.seen_at
        if gap <= 0.0:
            return
        if gap > LOST_AFTER:
            target.at = position.copy()
        else:
            expected = target.at + target.velocity * gap
            target.at = expected + SIGHTING_GAIN * (position - expected)
            target.velocity = target.velocity + SIGHTING_SPEED_GAIN / gap * (position - expected)
        target.seen_at = t

    def observe(self, t, position, footprint, seen, linked):
        for name, offset in seen.items():
            self.sighting(t, name, position[:2] + offset)
        if self.following:
            in_view = [float(np.hypot(*seen[name])) for name in self.known if name in seen]
            self.followed += min(t - self._observed, 0.5) * len(in_view) / max(1, len(self.targets))
            self._distances += in_view
            self._in_view.append(len(in_view))
        self._observed = t

    def report(self):
        if not self.known:
            return "found nothing to track"
        names = self.names
        if not self._distances:
            return f"on the way to {names}"
        n = len(self.targets)
        missing = "".join(f", never found {name}" for name in self.targets if name not in self.known)
        together = f", all {n} in view {np.mean(np.array(self._in_view) == n) * 100:.0f}% of the time" if n > 1 else ""
        return (f"followed {names} for {self.followed:.0f}/{self.duration:.0f} s, "
                f"{np.mean(self._distances):.1f} m away on average{together}{missing}")


def _middle(places) -> tuple[np.ndarray, float]:
    """The point whose farthest place is nearest, and how far that is: the smallest circle around all places."""
    p = np.array(places, dtype=float)
    if len(p) < 3:
        middle = p.mean(axis=0)
        return middle, float(np.hypot(*(p[0] - middle)))
    choices = [(a + b) / 2.0 for a, b in combinations(p, 2)]    # it touches two of them, or three
    for a, b, c in combinations(p, 3):
        sides = 2.0 * np.array([b - a, c - a])
        if abs(np.linalg.det(sides)) > 1e-6:
            choices.append(np.linalg.solve(sides, [b @ b - a @ a, c @ c - a @ a]))
    farthest = [np.linalg.norm(p - q, axis=1).max() for q in choices]
    best = int(np.argmin(farthest))
    return choices[best], float(farthest[best])


class _Follow(Step):
    kind = "follow"

    def __init__(self, role: Track, ctx: RoleContext) -> None:
        self.role, self.to_local, self.altitude = role, ctx.to_local, ctx.altitude
        self.heading = np.radians(ctx.heading)
        self.view = ctx.view / VIEW_MARGIN      # radius in view per metre of height, m
        self.ceiling = max(ctx.altitude, role.ceiling) if ctx.may_climb else ctx.altitude
        if role.circle > self.view * self.altitude:
            raise FleetConfigError(f"track: from {self.altitude:g} m up, the camera only sees a target inside a circle "
                                   f"of up to {self.view * self.altitude:.1f} m")
        self.timeout = (ctx.patience + 60.0 + 2.0 * MAX_EXTENT / role.speed
                        + 3.0 * max(1, len(role.targets)) * (role.duration - role.followed))

        self.doing = "follow"
        self.looking: str | None = None     # the target it flies to because it is out of sight
        self.looking_since: float | None = None     # s, when it got there
        self.given_up: dict[str, float] = {}    # targets it can't find -> s when it tries again
        self.angle = 0.0            # how far along the spiral, rad
        self.elsewhere = False      # look around the centre of the search area, not where the target was
        self.bearing: float | None = None       # where on the circle, rad; None = not circling

    def start(self, run):
        self.role.following = True
        self.moved_at = run.time    # s, when a target last walked or was out of sight

    def update(self, run, dt):
        r, t = self.role, run.time
        if not r.known or r.followed >= r.duration:
            r.following = False
            return True
        unseen = {name: t - target.seen_at for name, target in r.known.items()}
        self.given_up = {name: until for name, until in self.given_up.items() if t < until and unseen[name] > LOST_AFTER}
        names = [name for name in r.known if name not in self.given_up] or list(r.known)
        targets = [r.known[name] for name in names]
        here = run.fc.estimate.position
        middle, spread = _middle([self.to_local(target.expected(t)) for target in targets])
        circle = r.circle if self._standing_still(targets, t) else 0.0
        needed = max(self.altitude, (spread + circle) / self.view)
        height = min(needed, self.ceiling)

        if self.looking not in names or unseen[self.looking] < SEEN_NOW:
            self.looking, self.looking_since = None, None
        if self.looking is None:
            oldest = max(names, key=unseen.get)
            arrived = np.hypot(*(here[:2] - middle)) < 0.5 * r.lane + circle and abs(here[2] - height) < 1.0
            if unseen[oldest] >= SEEN_NOW and needed > self.ceiling or unseen[oldest] > LOST_AFTER and arrived:
                self.looking = oldest

        yaw, turning = self.heading, np.zeros(2)
        if self.looking is not None:
            self.bearing = None
            spot, velocity = self._look(self.looking, unseen[self.looking], here, t, dt)
            self.doing = "look for" if self.looking_since is not None else "fly to"
            if self.looking_since is not None and len(names) > 1 and t - self.looking_since > LOOK_FOR:
                self.given_up[self.looking] = t + LOOK_FOR
        elif circle:
            spot, velocity, turning, yaw = self._around(middle, circle, here, dt)
            self.doing = "circle"
        else:
            self.bearing = None
            spot, self.doing = middle, "follow"
            velocity = np.mean([v.velocity if t - v.seen_at < MAX_GUESS else np.zeros(2) for v in targets], axis=0)
        run.fc.setpoint = Setpoint(horizontal="position", position_xy=spot, feedforward_xy=velocity,
                                   accel_feedforward_xy=turning, max_speed=r.speed, vertical="altitude",
                                   altitude=height, heading="yaw", yaw=yaw)
        return False

    def _standing_still(self, targets: list[_Sighted], t: float) -> bool:
        """All in view and not walking, for a while: one that has only just been found may turn out to walk."""
        limit = STILL_SPEED if self.bearing is None else 2.0 * STILL_SPEED
        if any(t - v.seen_at > LOST_AFTER or np.hypot(*v.velocity) > limit for v in targets):
            self.moved_at = t
        return t - self.moved_at > STILL_FOR

    def _look(self, name: str, unseen: float, here, t: float, dt: float):
        """Fly to where the target should be, then around it in a spiral. After that, look the same way in the
        middle of the search area, and so on in turn: the target may have hidden, or walked back."""
        r, target = self.role, self.role.known[name]
        spot = self.to_local(target.expected(t))
        if self.elsewhere:
            spot = self.to_local(r.center)
        if self.looking_since is None:
            self.angle, self.elsewhere = 0.0, False
            if unseen > LOST_AFTER and np.hypot(*(here[:2] - spot)) < 0.5 * r.lane:
                self.looking_since = t
        else:
            radius = r.lane * self.angle / (2.0 * np.pi)
            self.angle += r.speed * dt / max(radius, 0.5 * r.lane)
            spot = spot + radius * np.array([np.cos(self.angle), np.sin(self.angle)])
            if radius > max(r.radius, r.lane):
                self.angle, self.elsewhere = 0.0, not self.elsewhere
        return spot, target.velocity if unseen < MAX_GUESS else np.zeros(2)

    def _around(self, middle: np.ndarray, radius: float, here, dt: float):
        """Next place on the circle, its velocity and acceleration, and the yaw that faces the middle."""
        speed = min(self.role.speed, np.sqrt(CIRCLE_ACCEL * radius))
        if self.bearing is None:
            self.bearing = float(np.arctan2(*(here[:2] - middle)[::-1]))
        out = np.array([np.cos(self.bearing), np.sin(self.bearing)])
        if np.hypot(*(here[:2] - middle - radius * out)) < 1.0:     # wait for a drone that isn't there yet
            self.bearing += speed / radius * dt
            velocity, turning = speed * np.array([-out[1], out[0]]), -speed**2 / radius * out
        else:
            velocity = turning = np.zeros(2)
        return middle + radius * out, velocity, turning, float(np.arctan2(*-out[::-1]))

    def describe(self):
        return f"{self.doing} {self.looking or self.role.names}"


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

    def path(self):
        return np.vstack([np.tile(self.corners, (self.laps, 1)), self.corners[:1]])

    def outline(self):
        return np.vstack([self.corners, self.corners[:1]])

    def report(self):
        return f"{max(0, self.reached - 1) // len(self.corners)}/{self.laps} laps"


class _HoldUntil(Step):
    kind = "relay"

    def __init__(self, role: Relay, done: Callable[[], bool]) -> None:
        self.role, self.done, self.duration = role, done, max(role.duration - role.held, 0.01) if role.duration else 0.0
        self.before = role.held
        self.timeout = self.duration + 1.0 if self.duration else float("inf")

    def update(self, run, dt):
        self.role.held = self.before + run.step_time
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
        super().reset()
        self.samples = self.in_range = 0
        self.held = 0.0         # s

    def path(self):
        return self.position[None, :]

    def steps(self, ctx):
        return [*super().steps(ctx), _HoldUntil(self, ctx.others_done)]

    def time_left(self):
        return self.duration - self.held if self.duration else float("inf")

    def observe(self, t, position, footprint, seen, linked):
        self.samples += len(linked)
        self.in_range += sum(linked)

    def report(self):
        if not self.samples:
            return "no other drones to link"
        return f"others in range {self.in_range / self.samples * 100:.0f}% of the time"


class _Begin(Step):
    """Tells a script which of its steps is running."""

    kind = "begin"

    def __init__(self, script: Script, index: int) -> None:
        self.script, self.index = script, index

    def start(self, run):
        self.script.current, self.script.left_at = self.index, None


class WaitClear(Step):
    """Hold until `clear()`; after the timeout go ahead anyway, and the others have to make room."""

    kind = "wait for clear air"
    timeout = 60.0

    def __init__(self, clear: Callable[[], bool]) -> None:
        self.clear = clear

    def update(self, run, dt):
        return self.clear()


class Script(Role):
    """This drone's own list of steps, flown one after the other.

    goto: [x, y, z] or {position, speed, heading}; hover: seconds; yaw: degrees;
    circle: {center, radius, laps, speed, direction, face_center}; flip: roll | pitch;
    or any other role with its parameters. A role is flown at the height the drone has at that point.
    altitude: take-off height, m; None = the fleet's own altitude.
    """

    kind = "script"
    defaults = {"steps": [{"goto": [0, 30, 10]}, {"hover": 3}, {"goto": [20, 30, 10]}], "speed": 3,
                "altitude": None}

    def setup(self, steps, speed, altitude):
        self.speed = number(speed, "speed", MIN_SPEED, MAX_SPEED)
        self.altitude = None if altitude is None else number(altitude, "altitude", MIN_HEIGHT, MAX_HEIGHT)
        if not isinstance(steps, (list, tuple)) or not steps:
            raise FleetConfigError("steps must be a list with at least one step")
        self.items: list[tuple[str, Any]] = []
        for k, entry in enumerate(steps):
            try:
                self.items.append(self._item(entry))
            except (FleetConfigError, MissionError) as e:
                raise FleetConfigError(f"step {k + 1}: {e}") from None
        if not len(self.path()):
            raise FleetConfigError("the steps never go anywhere: add a goto, a circle or a task")

    def _item(self, entry) -> tuple[str, Any]:
        """Check one step and bring it into its full form."""
        if isinstance(entry, str):
            entry = {entry: None}
        if not isinstance(entry, dict) or len(entry) != 1:
            raise FleetConfigError(f"expected 'name: value', got {entry!r}")
        (kind, value), = entry.items()
        if kind in ROLES and kind != self.kind:
            role = make_role({kind: value})
            if isinstance(role, Relay) and not role.duration:
                raise FleetConfigError("relay needs a duration inside a script")
            return kind, role
        if kind == "goto":
            p = self._params(kind, value, "position", {"position": None, "speed": self.speed, "heading": None})
            at = p["position"]
            if not isinstance(at, (list, tuple)) or len(at) != 3:
                raise FleetConfigError(f"goto needs [x, y, z], got {at!r}")
            p["position"] = np.array([number(at[0], "x"), number(at[1], "y"),
                                      number(at[2], "goto height", MIN_HEIGHT, MAX_HEIGHT)])
            number(p["speed"], "speed", MIN_SPEED, MAX_SPEED)
            if p["heading"] is not None:
                number(p["heading"], "heading")
        elif kind in ("hover", "wait"):
            kind, p = "hover", self._params(kind, value, "duration", {"duration": 3})
            number(p["duration"], "duration", 0.0, 3600.0)
        elif kind == "yaw":
            p = self._params(kind, value, "heading", {"heading": None})
            number(p["heading"], "heading")
        elif kind == "circle":
            p = self._params(kind, value, None, {"center": None, "radius": None, "laps": 1, "speed": self.speed,
                                                 "direction": "ccw", "face_center": False})
            p["center"] = point(p["center"], "circle center")
            number(p["radius"], "radius", 1.0, MAX_EXTENT)
            number(p["laps"], "laps", 0.1, 50.0)
            number(p["speed"], "speed", MIN_SPEED, MAX_SPEED)
            if p["speed"] ** 2 / p["radius"] > MAX_TURN_ACCEL:
                raise FleetConfigError(f"circle is too tight for {p['speed']:g} m/s: use a radius of at least "
                                       f"{p['speed'] ** 2 / MAX_TURN_ACCEL:.1f} m")
            Circle(**p)     # checks the rest
        elif kind == "flip":
            p = self._params(kind, value, "axis", {"axis": "roll", "direction": 1})
            number(p["direction"], "direction")
            Flip(**p)
        else:
            known = ["goto", "hover", "yaw", "circle", "flip", *(k for k in ROLES if k != self.kind)]
            raise FleetConfigError(f"unknown step '{kind}' (known: {', '.join(known)})")
        return kind, p

    @staticmethod
    def _params(kind: str, value, short: str | None, defaults: dict) -> dict:
        """value: {name: value} pairs, or just the value of the parameter `short`."""
        if value is None:
            value = {}
        elif not isinstance(value, dict):
            if short is None:
                raise FleetConfigError(f"{kind} needs 'key: value' pairs, got {value!r}")
            value = {short: value}
        unknown = set(value) - set(defaults)
        if unknown:
            raise FleetConfigError(f"{kind}: unknown {sorted(unknown)} (known: {sorted(defaults)})")
        return {**defaults, **value}

    def reset(self):
        super().reset()
        self.current = -1       # index of the running step
        for _, item in self.items:
            if isinstance(item, Role):
                item.reset()

    def leave_off(self, position):
        if not 0 <= self.current < len(self.items):
            return
        kind, item = self.items[self.current]
        if isinstance(item, Role):
            item.leave_off(position)
        elif kind not in ("goto", "circle") and self.left_at is None:   # it has to happen at this spot
            self.left_at = np.array(position, dtype=float)

    def path(self):
        return self._places(self.items)

    def path_left(self):
        rest = self._places(self.items[max(0, self.current):], left=True)
        return rest if self.left_at is None else np.vstack([self.left_at, rest])

    def time_left(self):
        total = 0.0
        for kind, item in self.items[max(0, self.current):]:
            if isinstance(item, Role):
                total += item.time_left() - _length(item.path_left()) / item.speed
            elif kind == "hover":
                total += item["duration"]
            elif kind == "circle":
                total += 2.0 * np.pi * item["radius"] * max(0.0, item["laps"] - 1.0) / item["speed"]
        return total + _length(self.path_left()) / self.speed

    @staticmethod
    def _places(items, left: bool = False) -> np.ndarray:
        places = [np.zeros((0, 2))]
        for kind, item in items:
            if isinstance(item, Role):
                places.append(item.path_left() if left else item.path())
            elif kind == "goto":
                places.append(item["position"][None, :2])
            elif kind == "circle":
                angles = np.linspace(0, 2 * np.pi, 25)
                places.append(item["center"] + item["radius"] * np.column_stack([np.cos(angles), np.sin(angles)]))
        return np.vstack(places)

    def steps(self, ctx):
        out: list[Step] = []
        height, at = ctx.altitude, None         # where the previous step leaves the drone
        first = max(0, self.current)            # steps of a circle, flip, turn or hover start over
        for kind, item in self.items[:first]:
            if kind == "goto":
                height = float(item["position"][2])
        if self.left_at is not None:
            at = self.left_at
            out.append(Goto([*ctx.to_local(at), height], speed=self.speed, radius=WAYPOINT_RADIUS,
                            timeout=ctx.patience + 20.0 + 4.0 * MAX_EXTENT / self.speed))
        for k, (kind, item) in list(enumerate(self.items))[first:]:
            out.append(_Begin(self, k))
            if isinstance(item, Role):
                out += item.steps(replace(ctx, altitude=height))
                at = None if isinstance(item, Track) else item.path()[-1]   # who knows where a target leads
            elif kind == "goto":
                target = np.array([*ctx.to_local(item["position"][:2]), item["position"][2]])
                here = target[:2] if at is None else item["position"][:2] - at
                length = float(np.linalg.norm(here)) + abs(target[2] - height) + (MAX_EXTENT if at is None else 0)
                out.append(Goto(target, speed=item["speed"], radius=WAYPOINT_RADIUS, heading=item["heading"],
                                timeout=ctx.patience + 20.0 + 2.0 * length / item["speed"]))
                height, at = float(target[2]), item["position"][:2]
            elif kind == "circle":
                circle = Circle(**{**item, "center": [*ctx.to_local(item["center"]), height]})
                circle.timeout += ctx.patience + MAX_EXTENT
                out.append(circle)
                at = item["center"]
            elif kind == "flip":
                out += [WaitClear(ctx.clear), Flip(**item)]
            else:
                out.append({"hover": Hover, "yaw": Yaw}[kind](**item))
        out.append(_Begin(self, len(self.items)))
        return out

    def observe(self, t, position, footprint, seen, linked):
        if 0 <= self.current < len(self.items) and isinstance(self.items[self.current][1], Role):
            self.items[self.current][1].observe(t, position, footprint, seen, linked)

    def report(self):
        done = [f"{max(0, self.current)}/{len(self.items)} steps"]
        return ", ".join(done + [f"{kind} {item.report()}" for k, (kind, item) in enumerate(self.items)
                                 if isinstance(item, Role) and k <= self.current])


ROLES: dict[str, type[Role]] = {cls.kind: cls for cls in (Survey, Search, Track, Patrol, Relay, Script)}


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
