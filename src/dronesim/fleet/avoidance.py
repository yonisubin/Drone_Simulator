"""The radio between the drones. What each drone makes of the messages is firmware: `firmware/avoidance.hpp`
explains the rule (3D ORCA) and holds its constants."""

from __future__ import annotations

import numpy as np

from dronesim.firmware._core import HORIZON, MARGIN, Rank, nearest_allowed, safe_velocity, share_of_detour

__all__ = ["HORIZON", "MARGIN", "Beacons", "Rank", "nearest_allowed", "safe_velocity", "share_of_detour"]


class Beacons:
    """The latest message of every drone, and who could hear whom."""

    def __init__(self, n: int) -> None:
        self.t = 0.0
        self.position, self.velocity = np.zeros((n, 3)), np.zeros((n, 3))
        self.aim = np.zeros((n, 3))                 # velocity it is steering for
        self.goal = np.zeros((n, 3))                # spot it is heading to
        self.stops = np.zeros(n, dtype=bool)        # it will stop there (a circling drone doesn't)
        self.rank = np.full(n, Rank.FIXED)
        self.heard = np.zeros((n, n), dtype=bool)   # [i, j]: i received j's beacon

    def send(self, i: int, position, velocity, aim, goal, rank: Rank, stops: bool = True) -> None:
        self.position[i], self.velocity[i], self.aim[i], self.goal[i] = position, velocity, aim, goal
        self.rank[i], self.stops[i] = rank, stops
