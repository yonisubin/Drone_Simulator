"""A fleet flight in two stages: what the motors were told, then where that took the drones.

Stage 1 flies the fleet (`headless.FleetRun`) while `MotorLogRecorder` writes down the power of
every motor at every control tick. Stage 2 (`PositionRun`) needs only that motor log: it feeds the
recorded power to the same physics, with no sensors, flight controllers or coordinator, and gets
the position log that is played back.

Without a flight controller nothing corrects an error, and even a rounding error in the power would
grow into metres over a few minutes. So the log keeps every tick exactly as it was flown, along with
the drone's configuration and the gust seed, and stage 2 repeats the flight to the last digit.
"""

from __future__ import annotations

import math
import time
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from dronesim.config import DroneConfig, config_from_dict
from dronesim.fleet.config import FleetConfig, fleet_from_dict, fleet_to_dict
from dronesim.fleet.coordinator import Coordinator
from dronesim.fleet.flight_log import (
    LOG_RATE,
    FlightLog,
    FlightLogError,
    load_flight_log,
    read_npz,
    sample_states,
    write_npz,
)
from dronesim.fleet.simulation import COMMAND_STEPS, FleetSimulation

MOTOR_LOG_VERSION = 1
MOTOR_SUFFIX = "_motors"
TEXT_INTERVAL = 0.5     # s of sim time between samples of phases and role reports
END_TOLERANCE = 0.01    # m; stage 2 must end where stage 1 did


@dataclass
class MotorLog:
    fleet: FleetConfig
    cfg: DroneConfig                        # as flown: with the fleet's weather and loop rates
    commands: np.ndarray                    # (control ticks, drones, 4), power in 1/COMMAND_STEPS
    steps: int                              # physics ticks flown
    end_positions: np.ndarray               # (drones, 3), to check stage 2 against
    texts: list[list[list]]                 # as in FlightLog
    lost: dict[int, tuple[float, str]]      # as in FlightLog
    outcome: str = ""

    @property
    def power(self) -> np.ndarray:
        """Motor power, 0 to 1: (control ticks, drones, 4). Tick k starts at k / cfg.sim.firmware_hz seconds."""
        return self.commands / COMMAND_STEPS

    def save(self, path: str | Path) -> Path:
        info = {"motor_log": MOTOR_LOG_VERSION, "fleet": fleet_to_dict(self.fleet), "config": asdict(self.cfg),
                "steps": self.steps, "texts": self.texts, "outcome": self.outcome,
                "lost": [[i, t, reason] for i, (t, reason) in self.lost.items()]}
        return write_npz(path, info, commands=self.commands, end_positions=self.end_positions)


def motor_log_path(position_log: str | Path) -> Path:
    """Where the motor log belonging to a position log goes: next to it."""
    path = Path(position_log)
    return path.with_name(f"{path.stem}{MOTOR_SUFFIX}{path.suffix}")


def position_log_path(motor_log: str | Path) -> Path:
    """The reverse of `motor_log_path`; never the motor log itself."""
    path = Path(motor_log)
    stem = path.stem.removesuffix(MOTOR_SUFFIX)
    return path.with_name(f"{stem if stem and stem != path.stem else path.stem + '_positions'}{path.suffix}")


def load_log(path: str | Path) -> MotorLog | FlightLog:
    """Either kind of fleet log."""
    info, arrays = read_npz(path)
    if "motor_log" not in info:
        return load_flight_log(path)
    if info["motor_log"] != MOTOR_LOG_VERSION:
        raise FlightLogError(f"motor log version {info['motor_log']} is not supported (expected {MOTOR_LOG_VERSION})")
    try:
        log = MotorLog(fleet_from_dict(info["fleet"]), config_from_dict(info["config"]), arrays["commands"],
                       info["steps"], arrays["end_positions"], info["texts"],
                       {i: (t, reason) for i, t, reason in info["lost"]}, info["outcome"])
    except (ValueError, KeyError, TypeError) as e:
        raise FlightLogError(f"the motor log is damaged: {e}") from None
    ticks = -(-log.steps // log.cfg.sim.firmware_divider)
    if log.commands.shape != (ticks, len(log.fleet.drones), len(log.cfg.motor.layout)):
        raise FlightLogError("the motor log is incomplete")
    return log


class MotorLogRecorder:
    """Stage 1: create it before the flight starts, call `maybe_record()` along the way, `log()` at the end."""

    def __init__(self, sim: FleetSimulation, coordinator: Coordinator) -> None:
        self.sim, self.coordinator = sim, coordinator
        self._commands: list[np.ndarray] = []
        self._texts: list[list[list]] = [[] for _ in sim.sims]
        self._lost: dict[int, tuple[float, str]] = {}
        self._next_text = 0.0
        sim.on_command = self._record_command
        self.maybe_record()

    def _record_command(self, commands: np.ndarray) -> None:
        self._commands.append(np.rint(commands * COMMAND_STEPS).astype(np.uint16))

    def maybe_record(self) -> None:
        """What the motor power alone can't tell: losses, phases and role reports."""
        for i, reason in self.sim.lost.items():
            self._lost.setdefault(i, (self.sim.time, reason))
        if self.sim.time + 1e-9 >= self._next_text:
            self._record_texts()

    def _record_texts(self) -> None:
        now, c = self.sim.time, self.coordinator
        self._next_text = now + TEXT_INTERVAL
        for i, changes in enumerate(self._texts):
            text = [c.phases[i], c.step_text(i), c.report(i)]
            if not changes or changes[-1][1:] != text:
                changes.append([round(now, 3), *text])

    def log(self, outcome: str = "") -> MotorLog:
        self.maybe_record()
        self._record_texts()
        shape = (len(self._commands), len(self.sim.sims), len(self.sim.cfg.motor.layout))
        return MotorLog(self.coordinator.fleet, self.sim.cfg, np.array(self._commands, dtype=np.uint16).reshape(shape),
                        self.sim.steps, self.sim.positions, self._texts, self._lost, outcome)


class _RecordedPower:
    """Command source that repeats one drone's column of the log."""

    def __init__(self, commands: np.ndarray) -> None:
        self.commands = commands
        self.reset()

    def reset(self) -> None:
        self.next = 0

    def tick(self, t: float, dt: float, sensors=None) -> np.ndarray:
        self.next += 1
        return self.commands[self.next - 1] / COMMAND_STEPS


class PositionRun:
    """Stage 2: motor log in, position log out. Works a piece at a time, like `FleetRun`."""

    def __init__(self, motor_log: MotorLog, rate_hz: float = LOG_RATE) -> None:
        self.motor_log, self.period = motor_log, 1.0 / rate_hz
        sources = [_RecordedPower(motor_log.commands[:, i]) for i in range(len(motor_log.fleet.drones))]
        self.sim = FleetSimulation(motor_log.cfg, sources, motor_log.fleet.pads, with_sensors=False,
                                   markers=motor_log.fleet.markers,  # they react to the drones: repeated as well
                                   failures=motor_log.fleet.failure_times)
        self.wall_time = 0.0
        self._t: list[float] = []
        self._states: list[np.ndarray] = []
        self._targets: list[list] = []
        self._record()

    def _record(self) -> None:
        self._t.append(self.sim.time)
        self._states.append(sample_states(self.sim))
        self._targets.append([[*m.position, m.hidden] for m in self.sim.targets])
        self._next = self.sim.time + self.period

    @property
    def done(self) -> bool:
        return self.sim.steps >= self.motor_log.steps

    @property
    def progress(self) -> float:
        """0 to 1."""
        return self.sim.steps / self.motor_log.steps if self.motor_log.steps else 1.0

    def work(self, wall_seconds: float = float("inf")) -> None:
        start = now = time.perf_counter()
        while not self.done and now - start < wall_seconds:
            until_record = math.ceil((self._next - self.sim.time - 1e-9) / self.sim.dt)
            self.sim.run(min(max(1, until_record), self.motor_log.steps - self.sim.steps))
            if self.sim.time + 1e-9 >= self._next or self.done:
                self._record()
            now = time.perf_counter()
        self.wall_time += now - start

    @property
    def end_error(self) -> float:
        """How far, at worst, a drone ended from where it did in stage 1, m."""
        return float(np.linalg.norm(self.sim.positions - self.motor_log.end_positions, axis=1).max())

    @property
    def warning(self) -> str:
        """Not empty if the positions can't be trusted. Only possible once `done`."""
        if self.end_error <= END_TOLERANCE:
            return ""
        return (f"warning: the drones end up to {self.end_error:.2f} m from where they did when the motor log "
                "was made. The physics code has probably changed since; simulate the fleet again")

    def log(self) -> FlightLog:
        m = self.motor_log
        return FlightLog(m.fleet, m.cfg.environment.ground_altitude, np.array(self._t), np.stack(self._states),
                         m.texts, m.lost, m.outcome,
                         np.array(self._targets, dtype=np.float32).reshape(len(self._t), len(m.fleet.markers), 3))
