"""Formation geometry: where each slot sits relative to the formation's centre.

Offsets are horizontal metres in the formation's own frame, x = forward, y = left, centred on
the average slot. Neighbouring slots are never closer than `spacing`.
"""

from __future__ import annotations

from functools import lru_cache
from itertools import permutations

import numpy as np


def _line(n: int) -> np.ndarray:
    return np.array([[0.0, -i] for i in range(n)])


def _column(n: int) -> np.ndarray:
    return np.array([[-i, 0.0] for i in range(n)])


def _echelon(n: int) -> np.ndarray:
    d = np.sqrt(0.5)
    return np.array([[-i * d, -i * d] for i in range(n)])


def _wedge(n: int) -> np.ndarray:
    """Leader in front, the others alternating right and left on two trailing arms."""
    d = np.sqrt(0.5)
    out = [[0.0, 0.0]]
    for i in range(1, n):
        rank, side = (i + 1) // 2, -1 if i % 2 else 1
        out.append([-rank * d, side * rank * d])
    return np.array(out)


def _box(n: int) -> np.ndarray:
    columns = int(np.ceil(np.sqrt(n)))
    return np.array([[-(i // columns), -(i % columns)] for i in range(n)], dtype=float)


def _circle(n: int) -> np.ndarray:
    if n == 1:
        return np.zeros((1, 2))
    r = 0.5 / np.sin(np.pi / n)  # neighbours one unit apart along the chord
    a = 2 * np.pi * np.arange(n) / n
    return r * np.column_stack([np.cos(a), np.sin(a)])


FORMATIONS = {"line": _line, "column": _column, "wedge": _wedge, "echelon": _echelon,
              "box": _box, "circle": _circle}


def slot_offsets(kind: str, count: int, spacing: float, heading: float = 0.0) -> np.ndarray:
    """(count, 2) world-frame offsets from the formation centre. heading: rad, 0 = east."""
    unit = FORMATIONS[kind](count).astype(float)
    unit -= unit.mean(axis=0)
    c, s = np.cos(heading), np.sin(heading)
    return spacing * unit @ np.array([[c, s], [-s, c]])


@lru_cache(maxsize=None)
def _permutations(n: int) -> np.ndarray:
    return np.array(list(permutations(range(n))))


def assign_slots(starts, slots) -> np.ndarray:
    """slot index for each drone, minimising the total straight-line distance (exact, n <= 8)."""
    starts, slots = np.asarray(starts, dtype=float), np.asarray(slots, dtype=float)
    distance = np.linalg.norm(starts[:, None] - slots[None, :], axis=2)
    options = _permutations(len(starts))
    return options[distance[np.arange(len(starts)), options].sum(axis=1).argmin()]
