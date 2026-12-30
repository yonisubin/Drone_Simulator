"""What the drones' payloads can physically see and reach: a downward camera and a radio.

The camera is simplified to a circle on the ground below the drone (no tilt, no occlusion);
the radio to a fixed range. Also here: the things on the ground that the camera can see.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

CALM = 5.0              # s without a drone nearby before a target that ran away walks on
MAX_HIDE = 30.0         # s a target stays hidden at most, even with a drone above it
DARING = 15.0           # s it then takes no notice of drones
VARY_EVERY = 4.0        # s between changes of speed
RUN_AROUND = 10.0       # m around its path that a target without a hiding place runs about in


@dataclass(frozen=True)
class Marker:
    """Something on the ground that stands still, or walks along `path` and back again, over and over.

    `MovingMarker` adds what depends on chance or on the drones.
    """

    name: str
    path: tuple[tuple[float, float], ...]   # world (x, y), m; one point = stationary
    speed: float = 0.0                      # m/s
    vary: float = 0.0                       # 0..1, share by which the speed goes up and down
    pause: float = 0.0                      # s it stands still at every corner and end of the path
    notices: float = 0.0                    # m within which it notices a drone in the air and runs; 0 = never
    runs: float = 0.0                       # m/s when it runs
    hides: tuple[tuple[float, float], ...] = ()     # where it runs to, and can't be seen once it is there

    def at(self, t: float) -> np.ndarray:
        """World (x, y) at time t."""
        points = np.array(self.path, dtype=float)
        if len(points) == 1:
            return points[0]
        along = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
        s = self.speed * t % (2.0 * along[-1])
        s = min(s, 2.0 * along[-1] - s)     # the second half is the way back
        return np.array([np.interp(s, along, points[:, k]) for k in (0, 1)])


class MovingMarker:
    """Where a marker is during one flight. The same drone positions always give the same walk."""

    def __init__(self, marker: Marker, seed: int) -> None:
        self.marker, self.name = marker, marker.name
        self.position, self.hidden = marker.at(0.0), False
        self._plain = not (marker.vary or marker.pause or marker.notices)
        self._rng = np.random.default_rng(seed)
        points = np.array(marker.path, dtype=float)
        self._loop = np.vstack([points, points[-2::-1]])    # there and back
        self._next = 1                      # corner of the loop it walks to
        self._speed, self._speed_until = marker.speed, 0.0
        self._wait = 0.0                    # s left to stand still
        self._refuge: np.ndarray | None = None  # where it runs to
        self._stayed = self._quiet = self._daring = 0.0     # s: in the refuge, without a drone, without fear

    def at(self, t: float) -> np.ndarray:
        """World (x, y) after the last `update`."""
        return self.position

    def update(self, t: float, dt: float, drones: np.ndarray) -> None:
        """drones: (n, 3) positions of those in the air."""
        m = self.marker
        if self._plain:
            self.position = m.at(t)
            return
        self._daring = max(0.0, self._daring - dt)
        near = drones[np.linalg.norm(drones - [*self.position, 0.0], axis=1) < m.notices] if len(drones) else drones
        if self._refuge is not None:
            self._run(dt, near)
        elif len(near) and not self._daring:
            self._pick_refuge(near)
        elif self._wait > 0.0:
            self._wait -= dt
        else:
            if t >= self._speed_until:
                self._speed = m.speed * (1.0 + m.vary * self._rng.uniform(-1.0, 1.0))
                self._speed_until = t + VARY_EVERY
            if self._go(self._loop[self._next], self._speed * dt):
                self._next = self._next % (len(self._loop) - 1) + 1     # the last corner is the first one again
                self._wait = m.pause

    def _go(self, place: np.ndarray, step: float) -> bool:
        """One step towards a place; True once there."""
        way = place - self.position
        distance = float(np.hypot(*way))
        self.position = place.copy() if distance <= step else self.position + way * (step / distance)
        return distance <= step

    def _pick_refuge(self, near: np.ndarray) -> None:
        self._stayed = self._quiet = 0.0
        if self.marker.hides:
            hides = np.array(self.marker.hides, dtype=float)
            self._refuge = hides[np.argmin(np.linalg.norm(hides - self.position, axis=1))]
            return
        low, high = self._loop.min(axis=0) - RUN_AROUND, self._loop.max(axis=0) + RUN_AROUND
        choices = self._rng.uniform(low, high, (12, 2))
        room = np.linalg.norm(choices[:, None] - near[None, :, :2], axis=2).min(axis=1)
        self._refuge = choices[np.argmax(room)]

    def _run(self, dt: float, near: np.ndarray) -> None:
        if not self._go(self._refuge, self.marker.runs * dt):
            return
        self.hidden = bool(self.marker.hides)
        self._stayed += dt
        self._quiet = 0.0 if len(near) else self._quiet + dt
        if not self.hidden and len(near):
            self._pick_refuge(near)
        elif self._quiet >= CALM or self._stayed >= MAX_HIDE:
            self._refuge, self.hidden = None, False
            self._daring = DARING if len(near) else 0.0


def footprint_radius(height: float, fov_deg: float) -> float:
    """Radius (m) of the ground circle seen by a downward camera at `height`."""
    return max(0.0, height) * float(np.tan(np.radians(fov_deg) / 2.0))


def visible_markers(position, fov_deg: float, markers: list[Marker | MovingMarker], t: float = 0.0) -> dict[str, np.ndarray]:
    """The markers inside the camera footprint, and how far (east, north) of the drone each one is, m."""
    r = footprint_radius(position[2], fov_deg)
    offsets = {m.name: m.at(t) - position[:2] for m in markers}
    return {name: offset for name, offset in offsets.items() if np.hypot(*offset) <= r}


def link_matrix(positions: np.ndarray, radio_range: float) -> np.ndarray:
    """(n, n) booleans: which drones are within radio range of each other."""
    return np.linalg.norm(positions[:, None] - positions[None, :], axis=2) <= radio_range
