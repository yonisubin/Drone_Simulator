"""Convert physics-frame (ENU / FLU, z-up, right-handed) transforms to Ursina's frame.

Ursina configures Panda3D as y-up, left-handed: x right, y up, z forward. Mapping physics
(x, y, z) -> Ursina (x, z, y) is a single axis swap, which flips handedness exactly as needed,
so the same physical geometry is preserved. Rotations are converted as R' = P R P and passed
to Panda3D as matrices (no Euler/quaternion handedness pitfalls).
"""

from __future__ import annotations

import numpy as np

# Swap y and z. P is its own inverse.
P = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]])


def to_ursina(v) -> tuple[float, float, float]:
    """Physics vector/point -> Ursina coordinates."""
    return float(v[0]), float(v[2]), float(v[1])


def rotation_to_ursina(rot: np.ndarray) -> np.ndarray:
    return P @ rot @ P


def panda_matrix_rows(rot: np.ndarray, translation, scale=(1.0, 1.0, 1.0)) -> list[float]:
    """16 floats for panda3d Mat4 (row-vector convention: row i = image of basis vector i).

    rot/translation/scale are in physics coordinates; scale is along the object's local axes.
    """
    r = rotation_to_ursina(rot) @ np.diag(np.array(to_ursina(scale)))
    t = to_ursina(translation)
    rows = r.T  # row i = image of local basis i
    return [*rows[0], 0.0, *rows[1], 0.0, *rows[2], 0.0, *t, 1.0]


def rot_z(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
