"""Drones that keep a minimum distance by talking to each other (3D ORCA).

Five times a second every drone broadcasts a beacon: its own position and velocity estimate, the
velocity it is aiming for, the spot it is heading to, and how much right of way it has. Each drone then picks its own velocity from the
beacons it hears. Nobody decides for the others.

The rule is optimal reciprocal collision avoidance (van den Berg et al., 2011). For every other drone,
the velocities that would bring the two closer than the minimum distance within `HORIZON` seconds
form a cone. A plane next to that cone separates the allowed velocities from the rest, and each of
the two drones takes its share of the change. Of all allowed velocities the drone flies the one
closest to what its task wants: the smallest possible deviation at that moment. That is a local optimum;
it is not a search over whole routes.

Added to the published method:
- Drones can't change their velocity at once, so everything is judged from where they will be after
  their reaction time (`LAG`), or at their closest moment before that. Big changes take longer.
- A drone about to stop at its goal is also avoided there, not only on its present course.
- Right of way (`Rank`): a drone that can't dodge (take-off, landing, flip) has priority over one that
  waits too long, over one that works on the spot, over one that is passing by. It covers only what the drone has announced.
- Two drones that want the same spot take turns: the one with the lower number goes first.
"""

from __future__ import annotations

from enum import IntEnum

import numpy as np

MARGIN = 0.7            # m kept on top of the minimum distance: position noise and braking lag
HORIZON = 4.0           # s; conflicts further ahead than this are left alone
LAG = 0.4               # s a drone takes to reach a newly chosen velocity
ACCELERATION = 3.0      # m/s^2; a big change of velocity takes longer than LAG
CREEP = 0.2             # m/s; how far a drone with right of way may go beyond what it last announced
RECOVERY = 1.0          # s to restore the distance if it is ever undercut
MAX_CLIMB, MAX_SINK = 2.5, 1.8   # m/s while dodging, a little inside the flight controller's limits
MAX_DODGE_SPEED = 4.0   # m/s horizontally
FLOOR = 2.0             # m; dodging never goes lower than this
MAX_PEERS = 12          # nearest conflicts considered at once
HEAD_ON = 0.1           # sideways part of an approach below which the drones just pick a side
SOFTNESS = 1.0 / 30.0   # how readily a peer constraint gives when they can't all be met


class Rank(IntEnum):
    """Right of way. The higher rank keeps its course and the lower one makes the whole detour."""

    MOVING = 0
    WORKING = 1     # busy at one spot
    URGENT = 2      # has been held up for too long
    FIXED = 3       # follows its own course whatever happens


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


def share_of_detour(beacons: Beacons, i: int, j: int, distance: float) -> float:
    """How much of the change drone i makes for drone j, 0..1. Both sides get it from the same two
    beacons, so the shares always add up to 1 (or 0 if neither can dodge)."""
    mine, other = beacons.rank[i], beacons.rank[j]
    if mine == Rank.FIXED:
        return 0.0
    if mine != other:
        return float(mine < other)
    gap = beacons.goal[i] - beacons.goal[j]
    if float(gap @ gap) < distance * distance:      # both want the same spot
        return float(i > j)
    return 0.5


def _pick_a_side(offset: np.ndarray, relative: np.ndarray) -> np.ndarray:
    """The offset, turned a little if the drones are exactly in line. Otherwise both would brake and wait
    for ever: braking is the smallest change as long as no side is better than the other.

    They keep to the side they already pass on, or else each to its own right.
    """
    d = float(np.linalg.norm(offset))
    if d < 1e-6:
        return np.array([1e-3, 0.0, 0.0])
    ahead = offset / d
    speed = float(np.linalg.norm(relative))
    side = relative - float(relative @ ahead) * ahead
    sideways = float(np.linalg.norm(side))
    if speed > 0.5 and sideways > 0.02 * speed:
        if sideways > HEAD_ON * speed:
            return offset
        side = side / sideways
    else:
        side = np.array([ahead[1], -ahead[0], 0.0])
        if np.hypot(*ahead[:2]) < 0.1:      # one above the other: no left or right
            side = np.array([np.copysign(1.0, ahead[2]), 0.0, 0.0])
        side = side / np.linalg.norm(side)
    return offset - HEAD_ON * d * side      # as if the other were slightly to the opposite side


def _part(share: float, change: float, creep: float) -> float:
    if change <= 0.0:
        return 0.5 * change
    return share * change if share > 0.0 else -creep


def _overshoot(velocity: np.ndarray, aim: np.ndarray) -> np.ndarray:
    """How much further a drone gets while changing from velocity to aim than `LAG` accounts for."""
    change = velocity - aim
    size = np.linalg.norm(change, axis=-1, keepdims=True)
    return np.maximum(0.0, size / (2.0 * ACCELERATION) - LAG) * change


def orca_plane(offset: np.ndarray, own: np.ndarray, other: np.ndarray, distance: float,
               share: float) -> tuple[np.ndarray, float]:
    """(n, b): a velocity v of ours is allowed if n @ v >= b.

    offset: from us to the other drone; own, other: the velocities both announced.
    If they need to change, `share` of the change is ours. If there is room to spare, each may use half
    of it, whoever has right of way. Right of way also covers only what was announced: without a share
    we may still not turn towards the other faster than it can react (`CREEP` per decision).
    """
    relative = own - other
    offset = _pick_a_side(offset, relative)
    d2, r2 = float(offset @ offset), distance * distance
    if d2 <= r2:            # already too close: open the gap again, never narrow it
        d = np.sqrt(d2)
        n = -offset / d
        return n, float(n @ own) + _part(share, (distance - d) / RECOVERY - float(n @ relative), 0.0)
    w = relative - offset / HORIZON
    along = float(w @ offset)
    if along < 0.0 and along * along > r2 * float(w @ w):
        radius = distance / HORIZON             # the rounded tip of the cone
    else:
        cross = np.cross(offset, relative)
        b = float(offset @ relative)
        c = float(relative @ relative) - float(cross @ cross) / (d2 - r2)
        t = (b + np.sqrt(max(0.0, b * b - d2 * c))) / d2
        w = relative - t * offset
        radius = distance * t                   # its side
    length = float(np.linalg.norm(w))
    n = w / length if length > 1e-6 else -offset / np.sqrt(d2)
    return n, float(n @ own) + _part(share, radius - length, CREEP)


def nearest_allowed(wanted: np.ndarray, normals: np.ndarray, bounds: np.ndarray,
                    softness: np.ndarray) -> np.ndarray:
    """The v closest to `wanted` with normals @ v >= bounds.

    If the planes leave nothing over, each gives way in proportion to its softness squared, so there is
    always an answer. Exact active-set solution (Lawson-Hanson) of the dual problem.
    """
    gram = normals @ normals.T + np.diag(softness**2)
    need = bounds - normals @ wanted
    force = np.zeros(len(bounds))
    active = np.zeros(len(bounds), dtype=bool)
    for _ in range(4 * len(bounds)):
        gradient = need - gram @ force
        gradient[active] = -np.inf
        k = int(np.argmax(gradient))
        if gradient[k] <= 1e-9:
            break
        active[k] = True
        while True:
            trial = np.zeros(len(bounds))
            trial[active] = np.linalg.solve(gram[np.ix_(active, active)], need[active])
            negative = active & (trial <= 0.0)
            if not negative.any():
                force = trial
                break
            step = float(np.min(force[negative] / (force[negative] - trial[negative])))
            force = force + step * (trial - force)
            active &= force > 1e-12
    return wanted + normals.T @ force


def safe_velocity(beacons: Beacons, i: int, now: float, position: np.ndarray, velocity: np.ndarray,
                  wanted: np.ndarray, min_distance: float) -> tuple[np.ndarray, list[int]]:
    """The allowed velocity closest to `wanted`, and the drones that made it differ from `wanted`.

    Our own aim is taken from our last beacon too, not from the latest decision: both sides split the
    room between them from the same two messages, so together they can't use more than there is.
    """
    distance = min_distance + MARGIN
    offsets = beacons.position + beacons.velocity * (now - beacons.t) - position    # where they are by now
    gaps = np.linalg.norm(offsets, axis=1)
    # ... and after both have reacted, or when they pass each other if that is sooner: a fast pair would
    # otherwise look safely past each other while its closest moment is still to come
    closing = beacons.velocity - velocity
    passing = -np.einsum("ij,ij->i", offsets, closing) / np.maximum(np.einsum("ij,ij->i", closing, closing), 1e-9)
    offsets = offsets + np.clip(passing, 0.0, LAG)[:, None] * closing \
        + _overshoot(beacons.velocity, beacons.aim) - _overshoot(velocity, beacons.aim[i])
    speeds = np.linalg.norm(beacons.aim, axis=1)
    reach = distance + HORIZON * (np.maximum(speeds, np.linalg.norm(beacons.velocity, axis=1))
                                  + max(np.linalg.norm(velocity), np.linalg.norm(wanted)))
    near = np.nonzero(beacons.heard[i] & (gaps < reach))[0]
    near = near[np.argsort(gaps[near], kind="stable")][:MAX_PEERS]
    planes, peers, aim = [], [], beacons.aim[i]
    for j in near:
        share = share_of_detour(beacons, i, j, distance)
        if share == 0.0 and gaps[j] < min_distance and beacons.rank[i] != Rank.FIXED:
            share = 0.5     # right of way or not, never sit still inside the minimum distance
        planes.append(orca_plane(offsets[j], aim, beacons.aim[j], distance, share))
        peers.append(int(j))
        if share > 0.0:
            to_goal = float(np.linalg.norm(beacons.goal[j] - beacons.position[j]))
            if beacons.stops[j] and 0.5 < to_goal < HORIZON * speeds[j]:
                parked = beacons.goal[j] - position - LAG * velocity
                we_pass_at = float(np.linalg.norm(parked)) + distance
                if we_pass_at * speeds[j] > to_goal * float(np.linalg.norm(wanted)):    # not long before it arrives
                    planes.append(orca_plane(parked, aim, np.zeros(3), distance, 1.0))
                    peers.append(int(j))
    in_the_way = list(dict.fromkeys(j for j, (n, b) in zip(peers, planes) if float(n @ wanted) < b - 1e-3))
    if not in_the_way:
        return wanted, []
    up = np.array([0.0, 0.0, 1.0])
    lowest = max(-MAX_SINK, min(0.0, FLOOR - position[2]))
    limits = [(up, lowest), (-up, -MAX_CLIMB)]
    top_speed = max(MAX_DODGE_SPEED, float(np.hypot(*wanted[:2])))
    for _ in range(4):
        rows = planes + limits
        v = nearest_allowed(wanted, np.array([n for n, _ in rows]), np.array([b for _, b in rows]),
                            np.array([SOFTNESS] * len(planes) + [1e-3] * len(limits)))
        speed = float(np.hypot(v[0], v[1]))
        if speed <= 1.02 * top_speed:
            break
        limits.append((np.array([-v[0] / speed, -v[1] / speed, 0.0]), -top_speed))
    return v, in_the_way
