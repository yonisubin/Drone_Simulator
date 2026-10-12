"""Airframe parameters as configured into the flight controller.

These are the FC's *beliefs* about the drone (like parameters set in a ground-station app):
derived from the config file's spec values, not read from the live physics objects.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from dronesim.config import DroneConfig, FirmwareConfig


@dataclass(frozen=True)
class AirframeParams:
    mass: float
    gravity: float
    inertia: np.ndarray            # diag (Ixx, Iyy, Izz)
    motor_xy: np.ndarray           # (n, 2) motor positions, body FLU
    motor_spin: np.ndarray         # +1 CCW, -1 CW (seen from above)
    max_thrust_per_motor: float    # N at command 1.0, sea level
    torque_per_thrust: float       # rotor reaction torque per newton of thrust, m

    @property
    def motor_count(self) -> int:
        return len(self.motor_spin)

    @property
    def hover_thrust(self) -> float:
        return self.mass * self.gravity


@dataclass(frozen=True)
class FirmwareParams:
    airframe: AirframeParams
    fw: FirmwareConfig
    loop_hz: float


def firmware_params(cfg: DroneConfig) -> FirmwareParams:
    m = cfg.motor
    angles = np.radians([slot.angle_deg for slot in m.layout])
    airframe = AirframeParams(
        mass=cfg.frame.mass,
        gravity=cfg.sim.gravity,
        inertia=np.array(cfg.frame.inertia),
        motor_xy=cfg.frame.arm_length * np.column_stack([np.cos(angles), np.sin(angles)]),
        motor_spin=np.array([1.0 if slot.spin == "ccw" else -1.0 for slot in m.layout]),
        max_thrust_per_motor=m.k_thrust * m.omega_max**2,
        torque_per_thrust=m.k_torque / m.k_thrust,
    )
    return FirmwareParams(airframe=airframe, fw=cfg.firmware, loop_hz=cfg.sim.firmware_hz)
