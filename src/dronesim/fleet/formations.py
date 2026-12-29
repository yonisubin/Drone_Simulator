"""Formation geometry: where each slot sits relative to the formation's centre.

Offsets are horizontal metres in the formation's own frame, x = forward, y = left, centred on
the average slot. Neighbouring slots are never closer than `spacing`.
"""

from __future__ import annotations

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


def assign_slots(starts, slots) -> np.ndarray:
    """slot index for each drone, minimising the total straight-line distance (exact).

    Hungarian algorithm: drones are added one at a time, and each addition reshuffles the earlier
    ones along the cheapest chain of swaps. `u` and `v` are the usual row and column potentials.
    """
    starts, slots = np.asarray(starts, dtype=float), np.asarray(slots, dtype=float)
    n = len(starts)
    # Column n is a dummy that holds the drone being placed.
    cost = np.linalg.norm(starts[:, None] - slots[None, :], axis=2)
    u, v = np.zeros(n), np.zeros(n + 1)
    owner = np.full(n + 1, -1)  # drone in each slot
    for drone in range(n):
        owner[n] = drone
        slot = n
        best = np.full(n, np.inf)               # cheapest known way to reach each slot
        previous = np.full(n, n)                # the slot it is reached from
        visited = np.zeros(n + 1, dtype=bool)
        while owner[slot] >= 0:
            visited[slot] = True
            row = owner[slot]
            free = ~visited[:n]
            reduced = cost[row] - u[row] - v[:n]
            better = free & (reduced < best)
            best[better], previous[better] = reduced[better], slot
            slot = int(np.where(free, best, np.inf).argmin())
            delta = best[slot]
            u[owner[visited]] += delta
            v[visited] -= delta
            best[free] -= delta
        while slot != n:                        # shift everyone along the chain
            owner[slot] = owner[previous[slot]]
            slot = previous[slot]
    out = np.empty(n, dtype=int)
    out[owner[:n]] = np.arange(n)
    return out
