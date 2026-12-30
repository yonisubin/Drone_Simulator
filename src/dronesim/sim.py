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
from dronesim.physics import PhysicsWorld, RigidBodyState, SensorSuite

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

    Subclasses provide `dt` and `run()`.
    """

    dt: float

    def __init__(self) -> None:
        self.time_scale = 1.0
        self.paused = False
        self._accumulator = 0.0

    def run(self, ticks: int) -> None:
        """Advance by whole physics ticks."""
        raise NotImplementedError

    def step(self) -> None:
        self.run(1)

    def advance(self, real_dt: float) -> int:
        """Advance by a frame of wall-clock time. Returns the number of physics ticks run."""
        if self.paused:
            return 0
        self._accumulator += min(real_dt, MAX_FRAME_TIME) * self.time_scale
        n = int(self._accumulator / self.dt)
        self.run(n)
        self._accumulator -= n * self.dt
        return n

    def run_for(self, seconds: float) -> None:
        """Headless: run a fixed amount of simulated time as fast as possible."""
        self.run(round(seconds / self.dt))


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
        self._divider = cfg.sim.firmware_divider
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

    def run(self, ticks: int) -> None:
        """Physics ticks, with the control loop before every one where it is due."""
        divider, end = self._divider, self.steps + ticks
        while self.steps < end:
            since_control = self.steps % divider
            if since_control == 0:
                self._control()
            n = min(divider - since_control, end - self.steps)
            self.world.step(self.motor_command, n)
            self.steps += n

    def _control(self) -> None:
        readings = self.sensors.sample(self.world) if self.with_sensors else None
        command = np.asarray(self.source.tick(self.world.time, self.control_dt, readings), dtype=float)
        self.motor_command = np.minimum(np.maximum(command, 0.0), 1.0)
        if self.command_steps:
            self.motor_command = np.rint(self.motor_command * self.command_steps) / self.command_steps
