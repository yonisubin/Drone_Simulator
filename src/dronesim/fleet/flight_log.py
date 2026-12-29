"""Fleet flights computed in advance: record one to a file, and play it back.

A flight log (.npz) holds the state of every drone at 25 Hz plus the fleet description and what
each drone was doing, so it can be watched at any speed without computing physics again.

`FleetReplay` and `ReplayCoordinator` offer the parts of `FleetSimulation` and `Coordinator` that
the fleet viewer uses.
"""

from __future__ import annotations

import json
import re
import zipfile
from bisect import bisect_right
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from dronesim.config import DroneConfig, with_environment
from dronesim.fleet.config import FleetConfig, fleet_from_dict, fleet_to_dict
from dronesim.fleet.coordinator import Coordinator
from dronesim.fleet.simulation import FleetSimulation
from dronesim.physics.rigid_body import RigidBodyState
from dronesim.physics.world import PhysicsWorld

LOG_VERSION = 1
LOG_RATE = 25.0         # Hz of sim time; playback interpolates in between
TEXT_INTERVAL = 0.5     # s of sim time between samples of phases and role reports
MAX_PLAYBACK_FRAME = 0.5  # s of wall time; a longer hiccup must not skip part of the flight

# Columns of `FlightLog.states`.
POSITION, VELOCITY, QUAT = slice(0, 3), slice(3, 6), slice(6, 10)
OMEGA, COMMAND, WIND = slice(10, 14), slice(14, 18), slice(18, 21)
CRASHED, ON_GROUND = 21, 22
STATE_COLUMNS = 23


class FlightLogError(ValueError):
    pass


@dataclass
class FlightLog:
    fleet: FleetConfig
    ground_altitude: float                  # m above sea level
    t: np.ndarray                           # (samples,)
    states: np.ndarray                      # (samples, drones, STATE_COLUMNS)
    texts: list[list[list]]                 # per drone: [time, phase, step, report] at every change
    lost: dict[int, tuple[float, str]] = field(default_factory=dict)  # drone -> (time, reason)
    outcome: str = ""

    def save(self, path: str | Path) -> Path:
        path = Path(path)
        info = {"version": LOG_VERSION, "fleet": fleet_to_dict(self.fleet), "ground_altitude": self.ground_altitude,
                "texts": self.texts, "lost": [[i, t, reason] for i, (t, reason) in self.lost.items()],
                "outcome": self.outcome}
        with open(path, "wb") as f:  # an open file, because savez adds .npz to bare names
            np.savez_compressed(f, t=self.t, states=self.states,
                                info=np.frombuffer(json.dumps(info).encode(), dtype=np.uint8))
        return path


def default_log_path(fleet_name: str) -> Path:
    """In the current folder. Fleet names are free text, so anything unusual in them is replaced."""
    return Path(f"fleetlog_{re.sub(r'[^A-Za-z0-9_-]', '_', fleet_name)}.npz")


def load_flight_log(path: str | Path) -> FlightLog:
    try:
        with np.load(path, allow_pickle=False) as data:
            t, states = data["t"], data["states"]
            info = json.loads(data["info"].tobytes())
        if info["version"] != LOG_VERSION:
            raise FlightLogError(f"flight log version {info['version']} is not supported (expected {LOG_VERSION})")
        fleet = fleet_from_dict(info["fleet"])
        if not len(t) or states.shape != (len(t), len(fleet.drones), STATE_COLUMNS):
            raise FlightLogError("the flight log is incomplete")
        return FlightLog(fleet, info["ground_altitude"], t, states, info["texts"],
                         {i: (when, reason) for i, when, reason in info["lost"]}, info["outcome"])
    except FlightLogError:
        raise
    except (ValueError, KeyError, TypeError, EOFError, zipfile.BadZipFile) as e:
        raise FlightLogError(f"not a fleet flight log: {e}") from None


class FleetLogRecorder:
    """Samples a whole fleet. Call `maybe_record()` after advancing the sim, `log()` at the end."""

    def __init__(self, sim: FleetSimulation, coordinator: Coordinator, rate_hz: float = LOG_RATE) -> None:
        self.sim, self.coordinator, self.period = sim, coordinator, 1.0 / rate_hz
        self.clear()

    def clear(self) -> None:
        """Start over, e.g. after the sim was reset."""
        self._t: list[float] = []
        self._states: list[np.ndarray] = []
        self._texts: list[list[list]] = [[] for _ in self.sim.sims]
        self._lost: dict[int, tuple[float, str]] = {}
        self._next = self._next_text = 0.0
        self.record()

    def maybe_record(self) -> None:
        if self.sim.time + 1e-9 >= self._next:
            self.record()

    def record(self) -> None:
        now = self.sim.time
        self._next = now + self.period
        rows = []
        for sim in self.sim.sims:
            drone = sim.world.drone
            s = drone.state
            rows.append([*s.position, *s.velocity, *s.quat, *drone.motors.omega, *sim.motor_command,
                         *sim.world.wind, drone.body.crashed, drone.body.on_ground])
        self._t.append(now)
        self._states.append(np.array(rows, dtype=np.float32))
        for i, reason in self.sim.lost.items():
            self._lost.setdefault(i, (now, reason))
        if now + 1e-9 >= self._next_text:
            self._record_texts(now)

    def _record_texts(self, now: float) -> None:
        self._next_text = now + TEXT_INTERVAL
        c = self.coordinator
        for i, changes in enumerate(self._texts):
            text = [c.phases[i], c.step_text(i), c.report(i)]
            if not changes or changes[-1][1:] != text:
                changes.append([round(now, 3), *text])

    def log(self, outcome: str = "") -> FlightLog:
        if self.sim.time > self._t[-1]:
            self.record()
        self._record_texts(self.sim.time)
        return FlightLog(self.coordinator.fleet, self.sim.cfg.environment.ground_altitude, np.array(self._t),
                         np.stack(self._states), self._texts, self._lost, outcome)


class _ReplayDrone:
    """One drone's world, filled from the log. Has what the HUD reads from a `Simulation`."""

    def __init__(self, cfg: DroneConfig) -> None:
        self.world = PhysicsWorld(cfg, RigidBodyState())
        self.motor_command = np.zeros(4)

    @property
    def time(self) -> float:
        return self.world.time

    def show(self, t: float, row: np.ndarray) -> None:
        world, body = self.world, self.world.drone.body
        world.time = t
        body.state = RigidBodyState(position=row[POSITION], velocity=row[VELOCITY], quat=row[QUAT])
        body.crashed, body.on_ground = row[CRASHED] > 0.5, row[ON_GROUND] > 0.5
        world.drone.motors.omega = row[OMEGA]
        self.motor_command = row[COMMAND]
        world._sample_environment()
        world.wind = row[WIND]


class FleetReplay:
    """Stands in for a `FleetSimulation` in the viewer: moves through a log instead of computing."""

    def __init__(self, cfg: DroneConfig, log: FlightLog) -> None:
        self.cfg = with_environment(cfg, altitude=log.ground_altitude)
        self.log = log
        self.start, self.duration = float(log.t[0]), float(log.t[-1])
        self.time_scale, self.paused = 1.0, False
        self.sims = [_ReplayDrone(self.cfg) for _ in log.fleet.drones]
        self.reset()

    def reset(self) -> None:
        self.seek(self.start)

    def advance(self, real_dt: float) -> None:
        if not self.paused:
            self.seek(self.time + min(real_dt, MAX_PLAYBACK_FRAME) * self.time_scale)

    def seek(self, t: float) -> None:
        """Jump to any moment of the flight."""
        self.time = float(np.clip(t, self.start, self.duration))
        times, states = self.log.t, self.log.states
        i = int(np.clip(np.searchsorted(times, self.time, side="right") - 1, 0, max(len(times) - 2, 0)))
        a = states[i].astype(float)
        if len(times) > 1:
            b = states[i + 1].astype(float)
            b[np.sum(a[:, QUAT] * b[:, QUAT], axis=1) < 0, QUAT] *= -1.0  # same rotation, shorter path
            f = (self.time - times[i]) / (times[i + 1] - times[i])
            a += f * (b - a)
            a[:, QUAT] /= np.linalg.norm(a[:, QUAT], axis=1, keepdims=True)
        self.positions = a[:, POSITION]
        for drone, row in zip(self.sims, a):
            drone.show(self.time, row)


class ReplayCoordinator:
    """Stands in for a `Coordinator` in the viewer: says what each drone was doing at this moment."""

    def __init__(self, replay: FleetReplay) -> None:
        self.replay = replay
        self.fleet, self.pads = replay.log.fleet, replay.log.fleet.pads
        self._times = [[change[0] for change in changes] for changes in replay.log.texts]

    def _text(self, i: int) -> list:
        return self.replay.log.texts[i][max(0, bisect_right(self._times[i], self.replay.time) - 1)]

    @property
    def finished(self) -> bool:
        return self.replay.time >= self.replay.duration

    @property
    def lost(self) -> dict[int, str]:
        return {i: reason for i, (t, reason) in self.replay.log.lost.items() if t <= self.replay.time}

    @property
    def phases(self) -> list[str]:
        return [self._text(i)[1] for i in range(len(self.fleet.drones))]

    def step_text(self, i: int) -> str:
        return self._text(i)[2]

    def report(self, i: int) -> str:
        return self._text(i)[3]
