"""Cascaded flight controller, the "firmware" running at the MCU loop rate.

    position --P--> velocity --PID--> acceleration --> thrust vector (tilt + collective)
                                                          |
                                attitude --P--> body rates --PID--> angular accel --> torque
                                                                                         |
                                                                       mixer --> 4 motor commands

The pilot (keyboard or mission) provides a `Setpoint`, choosing per channel what it commands:
- horizontal: "attitude" (roll/pitch angles), "velocity" (m/s, world), "position" (m, with
              optional velocity feed-forward for moving targets) or "rates" (body rates in
              rad/s, acro - attitude is not held; used for flips)
- vertical:   "climb_rate" (m/s), "altitude" (m above home) or "thrust" (collective as a
              fraction of hover thrust, open loop)
- heading:    "yaw_rate" (rad/s) or "yaw" (rad); ignored in "rates" mode
Rate-type commands move an internal *hold* target, so releasing the sticks holds the current
altitude / position / heading.

The FC sees only `SensorReadings` (through its estimator) and outputs motor commands.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from dronesim.firmware.estimator import Estimate, Estimator
from dronesim.firmware.mixer import Mixer
from dronesim.firmware.params import FirmwareParams
from dronesim.firmware.pid import Pid
from dronesim.hal import SensorReadings
from dronesim.math3d import (
    cross3,
    quat_conjugate,
    quat_from_euler,
    quat_from_rotmat,
    quat_multiply,
    quat_to_rotmat,
    wrap_angle,
)

TAKEOFF_CLIMB_RATE = 0.2     # m/s of commanded climb that counts as "take off"
TAKEOFF_ALTITUDE_MARGIN = 0.3  # m above current estimate for altitude setpoints
HOLD_LEASH = 2.0             # m, max distance hold targets may run ahead of the estimate
LAND_DETECT_TIME = 0.5       # s of "can't descend further" before declaring landed
ACRO_MAX_RATE_DEG = 1000.0   # deg/s, body-rate limit in "rates" mode (flips)


@dataclass
class Setpoint:
    horizontal: str = "attitude"
    roll: float = 0.0
    pitch: float = 0.0
    velocity_xy: np.ndarray = field(default_factory=lambda: np.zeros(2))
    position_xy: np.ndarray = field(default_factory=lambda: np.zeros(2))
    feedforward_xy: np.ndarray = field(default_factory=lambda: np.zeros(2))  # position mode, m/s
    accel_feedforward_xy: np.ndarray = field(default_factory=lambda: np.zeros(2))  # position mode, m/s^2
    max_speed: float | None = None
    body_rates: np.ndarray = field(default_factory=lambda: np.zeros(3))      # rates mode, rad/s
    vertical: str = "climb_rate"
    climb_rate: float = 0.0
    altitude: float = 0.0
    thrust: float = 1.0                                                      # x hover thrust
    heading: str = "yaw_rate"
    yaw_rate: float = 0.0
    yaw: float = 0.0


class FlightController:
    def __init__(self, params: FirmwareParams) -> None:
        self.params = params
        af, fw = params.airframe, params.fw
        self.af, self.fw = af, fw
        self.estimator = Estimator(fw.estimator, af.gravity)
        self.mixer = Mixer(af, fw.idle_command)
        dfh = fw.d_filter_hz
        self.rate_pids = [Pid(fw.rate_pid.roll, dfh), Pid(fw.rate_pid.pitch, dfh), Pid(fw.rate_pid.yaw, dfh)]
        lim = fw.limits
        self.vel_pids = [Pid(fw.velocity_pid.xy, dfh, lim.max_accel), Pid(fw.velocity_pid.xy, dfh, lim.max_accel),
                         Pid(fw.velocity_pid.z, dfh, af.gravity)]
        self.max_tilt = np.radians(lim.max_tilt_deg)
        self.max_rate = np.radians([lim.max_rate_deg, lim.max_rate_deg, lim.max_yaw_rate_deg])
        self.max_acro_rate = np.radians(ACRO_MAX_RATE_DEG)
        self.angle_p = np.array(fw.angle_p)
        self.reset()

    # --- state management ----------------------------------------------------------------------

    def reset(self) -> None:
        self.estimator.reset()
        self.armed = False
        self.landed = True
        self.setpoint = Setpoint()
        self.motor_command = np.zeros(self.af.motor_count)
        self.collective = 0.0
        self.rate_setpoint = np.zeros(3)
        self.attitude_setpoint = np.array([1.0, 0.0, 0.0, 0.0])
        self._land_timer = 0.0
        self._reset_controllers()
        self._capture_holds()

    @property
    def estimate(self) -> Estimate:
        return self.estimator.estimate

    def _reset_controllers(self) -> None:
        for pid in (*self.rate_pids, *self.vel_pids):
            pid.reset()

    def _capture_holds(self) -> None:
        est = self.estimate
        self.hold_xy = est.position[:2].copy()
        self.hold_z = float(est.position[2])
        self.hold_yaw = est.euler[2]

    def arm(self) -> None:
        self.armed = True
        self.landed = True
        self._reset_controllers()
        self._capture_holds()

    def disarm(self) -> None:
        self.armed = False
        self.motor_command = np.zeros(self.af.motor_count)

    def engage(self) -> None:
        """Take over (e.g. switching from RAW mode): hold whatever the drone is doing now."""
        est = self.estimate
        self.armed = True
        self.landed = est.position[2] < 0.2 and abs(est.velocity[2]) < 0.3
        self._reset_controllers()
        self._capture_holds()

    # --- main loop -------------------------------------------------------------------------------

    def update_estimate(self, readings: SensorReadings, dt: float) -> Estimate:
        return self.estimator.update(readings, dt)

    def tick(self, t: float, dt: float, sensors: SensorReadings) -> np.ndarray:
        """CommandSource interface: one firmware loop iteration."""
        self.update_estimate(sensors, dt)
        return self.control(dt)

    def control(self, dt: float) -> np.ndarray:
        if not self.armed:
            self._reset_controllers()
            self._capture_holds()
            self.motor_command = np.zeros(self.af.motor_count)
            return self.motor_command
        sp, est = self.setpoint, self.estimate

        if self.landed:
            self._capture_holds()
            if not (self.estimator.home_ready and self._wants_takeoff(sp, est)):
                self._reset_controllers()
                self.collective = 0.0
                self.motor_command = np.full(self.af.motor_count, self.fw.idle_command)
                return self.motor_command
            self.landed = False
            self._land_timer = 0.0

        if sp.vertical == "thrust":
            if sp.horizontal in ("velocity", "position"):
                raise ValueError("vertical 'thrust' only combines with 'attitude' or 'rates'")
            self.hold_z = float(est.position[2])
            self.vel_pids[2].reset()
            az = 0.0
        else:
            az = self._vertical(sp, est, dt)
        if sp.horizontal == "rates":
            self.hold_xy, self.hold_yaw = est.position[:2].copy(), est.euler[2]
            q_sp = est.quat
            collective = self._open_loop_collective(sp, az)
            rate_sp = np.clip(np.asarray(sp.body_rates, dtype=float), -self.max_acro_rate, self.max_acro_rate)
        else:
            q_sp, collective = self._thrust_and_attitude(sp, est, az, dt)
            if sp.vertical == "thrust":
                collective = self._open_loop_collective(sp, az)
            rate_sp = self._attitude_to_rates(sp, est, q_sp)
        torque = self._rates_to_torque(est, rate_sp, dt)

        self.collective, self.attitude_setpoint, self.rate_setpoint = collective, q_sp, rate_sp
        self.motor_command = np.maximum(self.mixer.commands(collective, torque), self.fw.idle_command)
        self._detect_landing(sp, est, dt)
        return self.motor_command

    # --- loops -----------------------------------------------------------------------------------

    def _open_loop_collective(self, sp: Setpoint, az: float) -> float:
        if sp.vertical == "thrust":
            return max(0.0, sp.thrust) * self.af.hover_thrust
        return self.af.mass * (self.af.gravity + az)

    @staticmethod
    def _wants_takeoff(sp: Setpoint, est: Estimate) -> bool:
        if sp.vertical == "climb_rate":
            return sp.climb_rate > TAKEOFF_CLIMB_RATE
        return sp.altitude > est.position[2] + TAKEOFF_ALTITUDE_MARGIN

    def _vertical(self, sp: Setpoint, est: Estimate, dt: float) -> float:
        lim, z = self.fw.limits, float(est.position[2])
        if sp.vertical == "climb_rate":
            climb = float(np.clip(sp.climb_rate, -lim.max_descent_rate, lim.max_climb_rate))
            self.hold_z = float(np.clip(self.hold_z + climb * dt, z - HOLD_LEASH, z + HOLD_LEASH))
            feedforward = climb
        else:
            self.hold_z, feedforward = sp.altitude, 0.0
        vz_sp = float(np.clip(self.fw.position_p.z * (self.hold_z - z) + feedforward,
                              -lim.max_descent_rate, lim.max_climb_rate))
        return self.vel_pids[2].update(vz_sp, est.velocity[2], dt)

    def _horizontal_accel(self, sp: Setpoint, est: Estimate, dt: float) -> np.ndarray:
        lim, xy = self.fw.limits, est.position[:2]
        if sp.horizontal == "velocity":
            v = np.asarray(sp.velocity_xy, dtype=float)
            self.hold_xy = self.hold_xy + v * dt
            offset = self.hold_xy - xy
            if np.linalg.norm(offset) > HOLD_LEASH:
                self.hold_xy = xy + offset / np.linalg.norm(offset) * HOLD_LEASH
            feedforward = v
        else:
            self.hold_xy = np.asarray(sp.position_xy, dtype=float).copy()
            feedforward = np.asarray(sp.feedforward_xy, dtype=float)
        v_sp = self.fw.position_p.xy * (self.hold_xy - xy) + feedforward
        max_speed = min(lim.max_speed, sp.max_speed) if sp.max_speed is not None else lim.max_speed
        speed = np.linalg.norm(v_sp)
        if speed > max_speed:
            v_sp *= max_speed / speed
        a_ff = np.asarray(sp.accel_feedforward_xy, dtype=float) if sp.horizontal == "position" else np.zeros(2)
        a = np.array([self.vel_pids[i].update(v_sp[i], est.velocity[i], dt, a_ff[i]) for i in range(2)])
        norm = np.linalg.norm(a)
        return a * (lim.max_accel / norm) if norm > lim.max_accel else a

    def _thrust_and_attitude(self, sp: Setpoint, est: Estimate, az: float, dt: float):
        af = self.af
        if sp.heading == "yaw_rate":
            self.hold_yaw = wrap_angle(self.hold_yaw + sp.yaw_rate * dt)
        else:
            self.hold_yaw = sp.yaw

        if sp.horizontal == "attitude":
            self.hold_xy = est.position[:2].copy()
            self.vel_pids[0].reset()
            self.vel_pids[1].reset()
            roll = float(np.clip(sp.roll, -self.max_tilt, self.max_tilt))
            pitch = float(np.clip(sp.pitch, -self.max_tilt, self.max_tilt))
            q_sp = quat_from_euler(roll, pitch, self.hold_yaw)
            r, p, _ = est.euler
            tilt_cos = max(np.cos(r) * np.cos(p), 0.5)
            return q_sp, af.mass * (af.gravity + az) / tilt_cos

        axy = self._horizontal_accel(sp, est, dt)
        force = af.mass * np.array([axy[0], axy[1], af.gravity + az])
        force[2] = max(force[2], 0.1 * af.hover_thrust)
        horizontal = np.linalg.norm(force[:2])
        max_horizontal = force[2] * np.tan(self.max_tilt)
        if horizontal > max_horizontal:
            force[:2] *= max_horizontal / horizontal
        z_b = force / np.linalg.norm(force)
        x_c = np.array([np.cos(self.hold_yaw), np.sin(self.hold_yaw), 0.0])
        y_b = cross3(z_b, x_c)
        y_b /= np.linalg.norm(y_b)
        x_b = cross3(y_b, z_b)
        q_sp = quat_from_rotmat(np.column_stack([x_b, y_b, z_b]))
        body_z = quat_to_rotmat(est.quat)[:, 2]
        return q_sp, max(0.0, float(force @ body_z))

    def _attitude_to_rates(self, sp: Setpoint, est: Estimate, q_sp: np.ndarray) -> np.ndarray:
        q_err = quat_multiply(quat_conjugate(est.quat), q_sp)
        if q_err[0] < 0:
            q_err = -q_err
        rate_sp = 2.0 * self.angle_p * q_err[1:]
        if sp.heading == "yaw_rate":  # feed-forward the commanded turn rate (world z, into body)
            rate_sp += quat_to_rotmat(est.quat).T @ np.array([0.0, 0.0, sp.yaw_rate])
        return np.clip(rate_sp, -self.max_rate, self.max_rate)

    def _rates_to_torque(self, est: Estimate, rate_sp: np.ndarray, dt: float) -> np.ndarray:
        inertia, w = self.af.inertia, est.rates
        alpha = np.array([self.rate_pids[i].update(rate_sp[i], w[i], dt) for i in range(3)])
        return inertia * alpha + cross3(w, inertia * w)

    def _detect_landing(self, sp: Setpoint, est: Estimate, dt: float) -> None:
        if sp.vertical == "thrust" or sp.horizontal == "rates":
            self._land_timer = 0.0  # open-loop manoeuvres can look like "stuck low" briefly
            return
        wants_down = (self.hold_z < est.position[2] - 0.1) or (sp.vertical == "climb_rate" and sp.climb_rate < 0)
        stuck = abs(est.velocity[2]) < 0.25 and self.collective < 0.6 * self.af.hover_thrust
        self._land_timer = self._land_timer + dt if (wants_down and stuck) else 0.0
        if self._land_timer >= LAND_DETECT_TIME:
            self.landed = True
            self._land_timer = 0.0
