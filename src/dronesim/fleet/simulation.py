"""Several drones flying at once: one full `Simulation` per drone, stepped in lockstep.

Every drone keeps its own physics, sensors and flight controller. The drones share the gust
seed, so they all fly in the same air, but each has its own sensor noise and biases.

The fleet also models what only exists between drones: collisions. Two airborne drones closer
than one airframe width lose their rotors and fall. Rotor wash on other drones is not modelled.
Planned failures do the same to a single drone at a given moment.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import Protocol

import numpy as np

from dronesim.config import DroneConfig
from dronesim.physics.payload import MovingMarker, link_matrix, visible_markers
from dronesim.physics import RigidBodyState
from dronesim.sim import CommandSource, FixedStepLoop, Simulation

COLLISION_CHECK_INTERVAL = 0.01  # s of sim time
COMMAND_STEPS = 65535            # motor commands have 16 bits, so a log can hold them exactly
OBSERVE_INTERVAL = 0.2           # s of sim time between listener.observe() calls


@dataclass
class FleetObservation:
    """What the payloads report: per drone the markers in view, and who is in radio range of whom."""

    t: float
    seen: list[dict[str, np.ndarray]]   # marker -> how far (east, north) of the drone it is, m
    links: np.ndarray


class FleetListener(Protocol):
    """Gets fleet-level events; the coordinator implements this."""

    def reset(self) -> None: ...
    def drone_lost(self, index: int, t: float, reason: str) -> None: ...
    def observe(self, obs: FleetObservation) -> None: ...


class FleetSimulation(FixedStepLoop):
    def __init__(self, cfg: DroneConfig, sources: list[CommandSource], pads,
                 listener: FleetListener | None = None, markers=(), camera_fov: float = 60.0,
                 radio_range: float = 60.0, with_sensors: bool = True,
                 failures: dict[int, float] | None = None) -> None:
        """pads: one (x, y) start position per source, world ENU, m. failures: drone index -> time, s."""
        super().__init__()
        if len(sources) != len(pads) or not sources:
            raise ValueError("need one pad per command source, and at least one drone")
        self.cfg = cfg
        self.dt = cfg.sim.dt
        self.listener = listener
        self.on_command: Callable[[np.ndarray], None] | None = None  # gets all commands (n, 4) every control tick
        self.failures = failures or {}
        self.markers, self.camera_fov, self.radio_range = tuple(markers), camera_fov, radio_range
        self.collision_distance = 2.0 * (cfg.frame.arm_length + cfg.aero.rotor_radius)
        self.sims = [
            Simulation(cfg, source, RigidBodyState(position=np.array([pad[0], pad[1], 0.0])),
                       sensor_seed=cfg.sensors.seed + i, command_steps=COMMAND_STEPS, with_sensors=with_sensors)
            for i, (source, pad) in enumerate(zip(sources, pads))
        ]
        self._collision_every = max(1, round(COLLISION_CHECK_INTERVAL / self.dt))
        self._observe_every = max(1, round(OBSERVE_INTERVAL / self.dt))
        self._periods = (cfg.sim.firmware_divider, self._collision_every, self._observe_every)
        self._clear()

    def _clear(self) -> None:
        self.steps = 0
        self._accumulator = 0.0
        self.lost: dict[int, str] = {}  # drone index -> reason
        self.targets = [MovingMarker(m, seed) for seed, m in enumerate(self.markers)]
        self.min_separation = np.inf    # closest two airborne drones have come, m

    def reset(self) -> None:
        for i in self.lost:
            self.sims[i].world.drone.motors.health[:] = 1.0  # undo disable()
        if self.listener is not None:
            self.listener.reset()
        for sim in self.sims:
            sim.reset()
        self._clear()

    @property
    def time(self) -> float:
        return self.sims[0].time

    @property
    def positions(self) -> np.ndarray:
        """True positions, (n, 3)."""
        return np.array([sim.world.drone.state.position for sim in self.sims])

    def disable(self, index: int, reason: str) -> None:
        """Stop a drone's rotors for good (until reset): it falls and counts as lost."""
        self.sims[index].world.drone.motors.health[:] = 0.0
        self._mark_lost(index, reason)

    def _mark_lost(self, index: int, reason: str) -> None:
        if index not in self.lost:
            self.lost[index] = reason
            if self.listener is not None:
                self.listener.drone_lost(index, self.time, reason)

    def run(self, ticks: int) -> None:
        end = self.steps + ticks
        while self.steps < end:
            # as far as nothing between the drones is due
            self._fly_apart(min(end - self.steps, *(every - self.steps % every for every in self._periods)))

    def _fly_apart(self, ticks: int) -> None:
        """At most up to the next control tick, collision check or observation."""
        for sim in self.sims:
            sim.run(ticks)
        if self.on_command is not None and self.steps % self.cfg.sim.firmware_divider == 0:
            self.on_command(np.array([sim.motor_command for sim in self.sims]))
        self.steps += ticks
        if self.steps % self._collision_every == 0:
            self._check_losses()
            self._move_targets()
        if self.listener is not None and self.steps % self._observe_every == 0:
            self.listener.observe(self._observation())

    def _move_targets(self) -> None:
        if self.targets:
            flying = np.array([sim.world.drone.state.position for sim in self.sims
                               if not sim.world.drone.body.on_ground]).reshape(-1, 3)
            for target in self.targets:
                target.update(self.time, self._collision_every * self.dt, flying)

    def _observation(self) -> FleetObservation:
        positions = self.positions
        in_sight = [m for m in self.targets if not m.hidden]
        return FleetObservation(self.time,
                                [visible_markers(p, self.camera_fov, in_sight, self.time) for p in positions],
                                link_matrix(positions, self.radio_range))

    def _check_losses(self) -> None:
        for i, t in self.failures.items():
            if self.time >= t and i not in self.lost and not self.sims[i].world.drone.body.on_ground:
                self.disable(i, "motor failure")
        for i, sim in enumerate(self.sims):
            if sim.world.drone.body.crashed:
                self._mark_lost(i, "crashed")
        flying = [i for i, sim in enumerate(self.sims)
                  if i not in self.lost and not sim.world.drone.body.on_ground]
        if len(flying) < 2:
            return
        p = self.positions[flying]
        a, b = np.triu_indices(len(flying), k=1)
        distance = np.linalg.norm(p[a] - p[b], axis=1)
        self.min_separation = min(self.min_separation, float(distance.min()))
        for k in np.nonzero(distance < self.collision_distance)[0]:
            self.disable(flying[a[k]], "collision")
            self.disable(flying[b[k]], "collision")
