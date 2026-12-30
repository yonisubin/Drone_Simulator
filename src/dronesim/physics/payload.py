"""What the drones' payloads can physically see and reach: a downward camera and a radio.

The camera is simplified to a circle on the ground below the drone (no tilt, no occlusion);
the radio to a fixed range. Also here: the things on the ground that the camera can see.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Marker:
    """Something on the ground that stands still, or walks along `path` and back again, over and over."""

    name: str
    path: tuple[tuple[float, float], ...]   # world (x, y), m; one point = stationary
    speed: float = 0.0                      # m/s

    def at(self, t: float) -> np.ndarray:
        """World (x, y) at time t."""
        points = np.array(self.path, dtype=float)
        if len(points) == 1:
            return points[0]
        along = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
        s = self.speed * t % (2.0 * along[-1])
        s = min(s, 2.0 * along[-1] - s)     # the second half is the way back
        return np.array([np.interp(s, along, points[:, k]) for k in (0, 1)])


def footprint_radius(height: float, fov_deg: float) -> float:
    """Radius (m) of the ground circle seen by a downward camera at `height`."""
    return max(0.0, height) * float(np.tan(np.radians(fov_deg) / 2.0))


def visible_markers(position, fov_deg: float, markers: list[Marker], t: float = 0.0) -> dict[str, np.ndarray]:
    """The markers inside the camera footprint, and how far (east, north) of the drone each one is, m."""
    r = footprint_radius(position[2], fov_deg)
    offsets = {m.name: m.at(t) - position[:2] for m in markers}
    return {name: offset for name, offset in offsets.items() if np.hypot(*offset) <= r}


def link_matrix(positions: np.ndarray, radio_range: float) -> np.ndarray:
    """(n, n) booleans: which drones are within radio range of each other."""
    return np.linalg.norm(positions[:, None] - positions[None, :], axis=2) <= radio_range
