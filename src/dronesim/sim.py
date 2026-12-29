"""Fixed-step simulation loop, independent of any renderer.

Physics always advances in exact cfg.sim.dt ticks. The command source (keyboard, scripted
timeline, flight-controller firmware) runs every `firmware_divider` physics ticks, like an MCU
control loop: the sensors are sampled, the source turns the readings into motor commands, and
those commands are held until the next control tick.

A renderer calls `advance(real_dt)` once per frame; an accumulator converts wall-clock time
(scaled by `time_scale`) into a whole number of physics ticks.
"""

from __future__ import annotations

from typing import Protocol

import numpy as np

from dronesim.config import DroneConfig
from dronesim.hal import SensorReadings
from dronesim.physics.rigid_body import RigidBodyState
from dronesim.physics.sensors import SensorSuite
from dronesim.physics.world import PhysicsWorld

# Longest wall-clock frame we try to catch up on. Slower frames make the sim run slower than
# real time instead of piling up physics work (avoids the "spiral of death").
MAX_FRAME_TIME = 0.1


class CommandSource(Protocol):
    def tick(self, t: float, dt: float, sensors: SensorReadings | None) -> np.ndarray:
        """Called at the control rate with fresh sensor readings. Returns motor commands in [0, 1]."""
        ...

    def reset(self) -> None: ...


class TimedCommandSequence:
    """Open-loop motor commands from a timeline of (duration_s, [m1, m2, m3, m4]) segments.

    The last segment's command is held forever.
    """

    def __init__(self, segments: list[tuple[float, list[float]]]) -> None:
        self.segments = [(float(d), np.asarray(c, dtype=float)) for d, c in segments]

    def tick(self, t: float, dt: float, sensors: SensorReadings | None = None) -> np.ndarray:
        elapsed = 0.0
        for duration, command in self.segments:
            elapsed += duration
            if t < elapsed:
                return command
        return self.segments[-1][1]

    def reset(self) -> None:
        pass


class FixedStepLoop:
    """Turns wall-clock frames, or a requested duration, into whole physics ticks.

    Subclasses provide `dt` and `step()`.
    """

    dt: float

    def __init__(self) -> None:
        self.time_scale = 1.0
        self.paused = False
        self._accumulator = 0.0

    def step(self) -> None:
        raise NotImplementedError

    def advance(self, real_dt: float) -> int:
        """Advance by a frame of wall-clock time. Returns the number of physics ticks run."""
        if self.paused:
            return 0
        self._accumulator += min(real_dt, MAX_FRAME_TIME) * self.time_scale
        n = int(self._accumulator / self.dt)
        for _ in range(n):
            self.step()
        self._accumulator -= n * self.dt
        return n

    def run_for(self, seconds: float) -> None:
        """Headless: run a fixed amount of simulated time as fast as possible."""
        for _ in range(round(seconds / self.dt)):
            self.step()


class Simulation(FixedStepLoop):
    def __init__(self, cfg: DroneConfig, source: CommandSource,
                 initial_state: RigidBodyState | None = None, seed: int | None = None,
                 sensor_seed: int | None = None, command_steps: int | None = None, with_sensors: bool = True) -> None:
        """seed: gusts, sensor_seed: sensor noise and biases (both default to the config's).
        command_steps: motor commands are rounded to this many steps, like on a digital ESC link.
        with_sensors: False hands the source None instead of readings, for sources that don't look."""
        super().__init__()
        self.cfg = cfg
        self.source = source
        self.command_steps, self.with_sensors = command_steps, with_sensors
        self.initial_state = (initial_state or RigidBodyState()).copy()
        self.world = PhysicsWorld(cfg, self.initial_state, seed)
        self.sensors = SensorSuite(cfg.sensors, sensor_seed)
        self.control_dt = 1.0 / cfg.sim.firmware_hz
        self.reset()

    def reset(self) -> None:
        self.world.reset(self.initial_state)
        self.sensors.reset()
        self.source.reset()
        self.motor_command = np.zeros(self.world.drone.motors.count)
        self.steps = 0
        self._accumulator = 0.0

    @property
    def dt(self) -> float:
        return self.world.dt

    @property
    def time(self) -> float:
        return self.world.time

    def step(self) -> None:
        """One physics tick, running the control loop first when it is due."""
        if self.steps % self.cfg.sim.firmware_divider == 0:
            self.last_readings = self.sensors.sample(self.world) if self.with_sensors else None
            command = self.source.tick(self.world.time, self.control_dt, self.last_readings)
            self.motor_command = np.clip(np.asarray(command, dtype=float), 0.0, 1.0)
            if self.command_steps:
                self.motor_command = np.rint(self.motor_command * self.command_steps) / self.command_steps
        self.world.step(self.motor_command)
        self.steps += 1
