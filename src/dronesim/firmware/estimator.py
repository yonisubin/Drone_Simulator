"""State estimation from sensor readings only.

Attitude: Mahony complementary filter. The gyro is integrated; the accelerometer slowly
corrects roll/pitch by comparing the measured specific force with the expected one,
(GPS-derived acceleration + g) - without that GPS term a quad accelerating sideways would
believe it is level. The magnetometer heading corrects yaw. An integral term learns the gyro bias.

Position/velocity: one small Kalman filter per world axis with state [p, v, accel_bias],
driven by the accelerometer rotated into the world frame and corrected by the barometer (z)
and GPS (x, y position and velocity). Positions are relative to "home" (the average of the
first baro/GPS samples after power-up), like a real FC.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from dronesim.config import EstimatorConfig
from dronesim.hal import SensorReadings
from dronesim.math3d import (
    IDENTITY_QUAT,
    cross3,
    quat_derivative,
    quat_from_euler,
    quat_normalize,
    quat_to_euler,
    quat_to_rotmat,
    wrap_angle,
)


HOME_BARO_SAMPLES = 25   # samples averaged to set the home altitude (~0.5 s at 50 Hz)
HOME_GPS_SAMPLES = 20    # samples averaged to set the home position (~2 s at 10 Hz)
GPS_ACCEL_TIMECONSTANT = 0.2  # s, low-pass on acceleration differentiated from GPS velocity
BIAS_LEARN_MAX_ERROR = 0.05   # rad (~3 deg): gyro bias is learned only below this attitude error


class RunningMean:
    """Average of the first `n` samples, then frozen."""

    def __init__(self, n: int) -> None:
        self.n = n
        self.count = 0
        self.value = None

    def add(self, sample):
        if self.count < self.n:
            self.count += 1
            self.value = sample if self.value is None else self.value + (sample - self.value) / self.count
        return self.value


class AxisKalman:
    """Constant-acceleration-input Kalman filter for one axis: state [p, v, b]."""

    def __init__(self, accel_noise: float, bias_noise: float) -> None:
        self.accel_noise = accel_noise
        self.bias_noise = bias_noise
        self.x = np.zeros(3)
        self.P = np.diag([1.0, 1.0, 0.1])

    def reset(self, position: float = 0.0, velocity: float = 0.0) -> None:
        self.x = np.array([position, velocity, 0.0])
        self.P = np.diag([1.0, 1.0, 0.1])

    def predict(self, accel: float, dt: float) -> None:
        p, v, b = self.x
        a = accel - b
        self.x = np.array([p + v * dt + 0.5 * a * dt * dt, v + a * dt, b])
        F = np.array([[1.0, dt, -0.5 * dt * dt], [0.0, 1.0, -dt], [0.0, 0.0, 1.0]])
        G = np.array([0.5 * dt * dt, dt, 0.0])
        Q = np.outer(G, G) * self.accel_noise**2
        Q[2, 2] += (self.bias_noise**2) * dt
        self.P = F @ self.P @ F.T + Q

    def correct(self, index: int, measurement: float, noise: float) -> None:
        """Scalar measurement of state component `index` (0 = position, 1 = velocity)."""
        innovation = measurement - self.x[index]
        s = self.P[index, index] + noise**2
        k = self.P[:, index] / s
        self.x = self.x + k * innovation
        self.P = self.P - np.outer(k, self.P[index, :])


@dataclass
class Estimate:
    quat: np.ndarray = field(default_factory=IDENTITY_QUAT.copy)
    rates: np.ndarray = field(default_factory=lambda: np.zeros(3))     # body, bias-corrected
    position: np.ndarray = field(default_factory=lambda: np.zeros(3))  # ENU relative to home
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))
    accel_world: np.ndarray = field(default_factory=lambda: np.zeros(3))  # excluding gravity

    @property
    def euler(self) -> tuple[float, float, float]:
        return quat_to_euler(self.quat)


class Estimator:
    def __init__(self, cfg: EstimatorConfig, gravity: float) -> None:
        self.cfg = cfg
        self.gravity = gravity
        self.axes = [AxisKalman(cfg.accel_process_noise, cfg.accel_bias_process_noise) for _ in range(3)]
        self.reset()

    def reset(self) -> None:
        self.estimate = Estimate()
        self.gyro_bias = np.zeros(3)
        self.initialized = False
        self._home_altitude = RunningMean(HOME_BARO_SAMPLES)
        self._home_gps = RunningMean(HOME_GPS_SAMPLES)
        self._last_heading: float | None = None
        self.gps_accel = np.zeros(3)
        self._prev_gps_velocity: np.ndarray | None = None
        self._prev_gps_time = 0.0
        for axis in self.axes:
            axis.reset()

    @property
    def home_ready(self) -> bool:
        """Home altitude and position are calibrated (pre-takeoff check)."""
        return (self._home_altitude.count >= self._home_altitude.n
                and self._home_gps.count >= self._home_gps.n)

    def _align(self, r: SensorReadings) -> None:
        """Initial attitude from gravity (accelerometer) and heading (magnetometer, if any)."""
        ax, ay, az = r.accel
        roll = np.arctan2(ay, az)
        pitch = np.arctan2(-ax, np.hypot(ay, az))
        yaw = r.mag_heading if r.mag_heading is not None else 0.0
        self.estimate.quat = quat_from_euler(roll, pitch, yaw)
        self.initialized = True

    def _update_gps_accel(self, t: float, velocity: np.ndarray) -> None:
        if self._prev_gps_velocity is not None and t > self._prev_gps_time:
            interval = t - self._prev_gps_time
            raw = (velocity - self._prev_gps_velocity) / interval
            self.gps_accel += (1.0 - np.exp(-interval / GPS_ACCEL_TIMECONSTANT)) * (raw - self.gps_accel)
        self._prev_gps_velocity, self._prev_gps_time = velocity.copy(), t

    def update(self, r: SensorReadings, dt: float) -> Estimate:
        cfg = self.cfg
        if r.mag_heading is not None:
            self._last_heading = r.mag_heading
        if r.gps_velocity is not None:
            self._update_gps_accel(r.t, r.gps_velocity)
        if not self.initialized:
            self._align(r)
        est = self.estimate
        q = est.quat
        rot = quat_to_rotmat(q)

        # --- attitude (Mahony) -----------------------------------------------------------
        # The accelerometer measures (world accel + g) in the body frame. Using GPS-derived world
        # acceleration as the reference keeps the tilt correction right while manoeuvring.
        tilt_error = np.zeros(3)
        reference = self.gps_accel + np.array([0.0, 0.0, self.gravity])
        a_norm, ref_norm = np.linalg.norm(r.accel), np.linalg.norm(reference)
        if a_norm > 1e-6 and abs(a_norm - ref_norm) < cfg.accel_gate:
            measured = r.accel / a_norm
            expected = rot.T @ (reference / ref_norm)
            tilt_error = cross3(measured, expected)
        yaw_error = 0.0
        if self._last_heading is not None:  # latest mag sample, applied every tick
            yaw_error = wrap_angle(self._last_heading - quat_to_euler(q)[2])
        heading_error = rot.T @ np.array([0.0, 0.0, yaw_error])
        error = cfg.attitude_kp * tilt_error + cfg.heading_kp * heading_error
        # Learn gyro bias only once converged; otherwise a large initial error winds it up.
        if np.linalg.norm(tilt_error) < BIAS_LEARN_MAX_ERROR and abs(yaw_error) < BIAS_LEARN_MAX_ERROR:
            self.gyro_bias -= cfg.attitude_ki * (tilt_error + cfg.heading_kp / cfg.attitude_kp * heading_error) * dt
        rates = r.gyro - self.gyro_bias
        est.quat = quat_normalize(q + quat_derivative(q, rates + error) * dt)
        est.rates = rates

        # --- position / velocity (Kalman per axis) -----------------------------------------
        rot = quat_to_rotmat(est.quat)
        accel_world = rot @ r.accel - np.array([0.0, 0.0, self.gravity])
        est.accel_world = accel_world
        for i, axis in enumerate(self.axes):
            axis.predict(accel_world[i], dt)
        if r.baro_altitude is not None:
            home = self._home_altitude.add(r.baro_altitude)
            self.axes[2].correct(0, r.baro_altitude - home, cfg.baro_noise)
        if r.gps_position is not None:
            home_gps = self._home_gps.add(r.gps_position.copy())
            for i in range(2):
                self.axes[i].correct(0, r.gps_position[i] - home_gps[i], cfg.gps_position_noise)
                if r.gps_velocity is not None:
                    self.axes[i].correct(1, r.gps_velocity[i], cfg.gps_velocity_noise)
            if r.gps_velocity is not None:
                self.axes[2].correct(1, r.gps_velocity[2], cfg.gps_velocity_noise)
        est.position = np.array([a.x[0] for a in self.axes])
        est.velocity = np.array([a.x[1] for a in self.axes])
        return est
