"""What the drones' payloads can physically see and reach: a downward camera and a radio.

The camera is simplified to a circle on the ground below the drone (no tilt, no occlusion);
the radio to a fixed range.
"""

from __future__ import annotations

import numpy as np


def footprint_radius(height: float, fov_deg: float) -> float:
    """Radius (m) of the ground circle seen by a downward camera at `height`."""
    return max(0.0, height) * float(np.tan(np.radians(fov_deg) / 2.0))


def visible_markers(position, fov_deg: float, markers) -> list[str]:
    """Names of the (name, (x, y)) markers inside the camera footprint."""
    r = footprint_radius(position[2], fov_deg)
    return [name for name, (x, y) in markers if np.hypot(position[0] - x, position[1] - y) <= r]


def link_matrix(positions: np.ndarray, radio_range: float) -> np.ndarray:
    """(n, n) booleans: which drones are within radio range of each other."""
    return np.linalg.norm(positions[:, None] - positions[None, :], axis=2) <= radio_range
