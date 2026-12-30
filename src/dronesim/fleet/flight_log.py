"""Where every drone was during a fleet flight: the position log, and its playback.

It is computed from a motor log (`motor_log.py`). A position log (.npz) holds the state of every drone
at 25 Hz plus the fleet description and what each drone was doing, so it can be watched at any speed
without computing physics again.

The browser plays it (`web/static/playback.js`); `states_at` is the same interpolation for Python.
"""

from __future__ import annotations

import json
import re
import zipfile
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from dronesim.fleet.config import FleetConfig, fleet_from_dict, fleet_to_dict
from dronesim.fleet.simulation import FleetSimulation

LOG_VERSION = 2
LOG_RATE = 25.0         # Hz of sim time; playback interpolates in between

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
    targets: np.ndarray | None = None       # (samples, markers, 3): x, y, hidden; None = none of them ever reacts

    def __post_init__(self) -> None:
        if self.targets is None:
            self.targets = np.array([[[*m.at(t), 0.0] for m in self.fleet.markers] for t in self.t],
                                    dtype=np.float32).reshape(len(self.t), len(self.fleet.markers), 3)

    def save(self, path: str | Path) -> Path:
        info = {"version": LOG_VERSION, "fleet": fleet_to_dict(self.fleet), "ground_altitude": self.ground_altitude,
                "texts": self.texts, "lost": [[i, t, reason] for i, (t, reason) in self.lost.items()],
                "outcome": self.outcome}
        return write_npz(path, info, t=self.t, states=self.states, targets=self.targets)


def write_npz(path: str | Path, info: dict, **arrays: np.ndarray) -> Path:
    path = Path(path)
    with open(path, "wb") as f:  # an open file, because savez adds .npz to bare names
        np.savez_compressed(f, info=np.frombuffer(json.dumps(info).encode(), dtype=np.uint8), **arrays)
    return path


def read_npz(path: str | Path) -> tuple[dict, dict[str, np.ndarray]]:
    try:
        with np.load(path, allow_pickle=False) as data:
            arrays = {name: data[name] for name in data.files}
        return json.loads(arrays.pop("info").tobytes()), arrays
    except (ValueError, KeyError, TypeError, AttributeError, EOFError, zipfile.BadZipFile) as e:
        raise FlightLogError(f"not a fleet log: {e}") from None


def default_log_path(fleet_name: str) -> Path:
    """In the current folder. Fleet names are free text, so anything unusual in them is replaced."""
    return Path(f"fleetlog_{re.sub(r'[^A-Za-z0-9_-]', '_', fleet_name)}.npz")


def load_flight_log(path: str | Path) -> FlightLog:
    info, arrays = read_npz(path)
    if "motor_log" in info:
        raise FlightLogError("this log holds motor power, not positions; run motors_to_positions.py on it first")
    try:
        if info["version"] not in (1, LOG_VERSION):     # 1: before targets could react
            raise FlightLogError(f"flight log version {info['version']} is not supported (expected {LOG_VERSION})")
        t, states, fleet = arrays["t"], arrays["states"], fleet_from_dict(info["fleet"])
        if not len(t) or states.shape != (len(t), len(fleet.drones), STATE_COLUMNS):
            raise FlightLogError("the flight log is incomplete")
        targets = arrays.get("targets")
        if targets is not None and targets.shape != (len(t), len(fleet.markers), 3):
            raise FlightLogError("the flight log is incomplete")
        return FlightLog(fleet, info["ground_altitude"], t, states, info["texts"],
                         {i: (when, reason) for i, when, reason in info["lost"]}, info["outcome"], targets)
    except FlightLogError:
        raise
    except (ValueError, KeyError, TypeError) as e:
        raise FlightLogError(f"the flight log is damaged: {e}") from None


def sample_states(sim: FleetSimulation) -> np.ndarray:
    """One row of `FlightLog.states` for this moment: (drones, STATE_COLUMNS)."""
    rows = []
    for one in sim.sims:
        drone = one.world.drone
        s = drone.state
        rows.append([*s.position, *s.velocity, *s.quat, *drone.motors.omega, *one.motor_command,
                     *one.world.wind, drone.body.crashed, drone.body.on_ground])
    return np.array(rows, dtype=np.float32)


def states_at(log: FlightLog, t: float) -> np.ndarray:
    """Every drone's state at any moment of the flight, interpolated: (drones, STATE_COLUMNS)."""
    times, states = log.t, log.states
    i = int(np.clip(np.searchsorted(times, t, side="right") - 1, 0, max(len(times) - 2, 0)))
    a = states[i].astype(float)
    if len(times) > 1:
        b = states[i + 1].astype(float)
        b[np.sum(a[:, QUAT] * b[:, QUAT], axis=1) < 0, QUAT] *= -1.0  # same rotation, shorter path
        a += (t - times[i]) / (times[i + 1] - times[i]) * (b - a)
        a[:, QUAT] /= np.linalg.norm(a[:, QUAT], axis=1, keepdims=True)
    return a
