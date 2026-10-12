"""Simulated sensor hardware: turns the true physical state into what the FC's sensors report.

- IMU (gyro + accelerometer), sampled every control tick. The accelerometer measures specific
  force (everything except gravity) in the body frame, so it reads +g "up" when resting. World
  acceleration is the average over the sample interval (finite difference of true velocity),
  like a real IMU's internal anti-alias filter. Both have white noise plus a constant bias
  drawn at power-up.
- Barometer: altitude above sea level + noise, at its own rate.
- Magnetometer: heading + noise (a simplification of a 3-axis mag after tilt compensation).
- GPS: local ENU position and velocity + noise, at its own (slow) rate.

Sensors live on the physics side because they need the truth; the firmware only receives
`SensorReadings` (see hal.py).
"""

from __future__ import annotations

import numpy as np

from dronesim.config import SensorConfig
from dronesim.hal import SensorReadings
from dronesim.math3d import quat_to_euler, quat_to_rotmat, wrap_angle
from dronesim.physics.world import PhysicsWorld


class SensorSuite:
    def __init__(self, cfg: SensorConfig, seed: int | None = None) -> None:
        self.cfg = cfg
        self.seed = cfg.seed if seed is None else seed
        self.reset()

    def reset(self) -> None:
        self.rng = np.random.default_rng(self.seed)
        self.gyro_bias = self.rng.normal(0.0, self.cfg.gyro_bias, 3)
        self.accel_bias = self.rng.normal(0.0, self.cfg.accel_bias, 3)
        self._prev_velocity: np.ndarray | None = None
        self._prev_time = 0.0
        self._next_baro = self._next_mag = self._next_gps = 0.0

    def _due(self, t: float, attr: str, rate_hz: float) -> bool:
        if t + 1e-9 >= getattr(self, attr):
            setattr(self, attr, getattr(self, attr) + 1.0 / rate_hz)
            return True
        return False

    def sample(self, world: PhysicsWorld) -> SensorReadings:
        cfg, rng = self.cfg, self.rng
        t = world.time
        s = world.drone.state
        rot = quat_to_rotmat(s.quat)

        if self._prev_velocity is None or t <= self._prev_time:
            accel_world = np.zeros(3)  # first sample: assume steady
        else:
            accel_world = (s.velocity - self._prev_velocity) / (t - self._prev_time)
        self._prev_velocity, self._prev_time = s.velocity.copy(), t
        specific_force = rot.T @ (accel_world + np.array([0.0, 0.0, world.gravity]))

        readings = SensorReadings(
            t=t,
            gyro=s.omega + self.gyro_bias + rng.normal(0.0, cfg.gyro_noise, 3),
            accel=specific_force + self.accel_bias + rng.normal(0.0, cfg.accel_noise, 3),
        )
        if self._due(t, "_next_baro", cfg.baro_rate_hz):
            readings.baro_altitude = world.env.altitude(s.position[2]) + rng.normal(0.0, cfg.baro_noise)
        if self._due(t, "_next_mag", cfg.mag_rate_hz):
            readings.mag_heading = wrap_angle(quat_to_euler(s.quat)[2] + rng.normal(0.0, cfg.mag_noise))
        if self._due(t, "_next_gps", cfg.gps_rate_hz):
            readings.gps_position = s.position + rng.normal(0.0, cfg.gps_position_noise, 3)
            readings.gps_velocity = s.velocity + rng.normal(0.0, cfg.gps_velocity_noise, 3)
        return readings
