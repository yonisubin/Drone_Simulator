"""The physical quadcopter: airframe rigid body driven by its motors.

This is the boundary the rest of the sim talks to: give it 4 motor commands per physics step
and it moves. Environment effects (air density, drag, wind) are passed in by the caller.
"""

from __future__ import annotations

import numpy as np

from dronesim.config import DroneConfig
from dronesim.physics.battery import Battery
from dronesim.physics.motor import MotorArray
from dronesim.physics.rigid_body import RigidBody, RigidBodyState


class DronePhysics:
    def __init__(self, cfg: DroneConfig, state: RigidBodyState | None = None) -> None:
        self.cfg = cfg
        self.body = RigidBody(cfg.frame, cfg.ground, cfg.sim.gravity, state)
        self.motors = MotorArray(cfg.motor, cfg.frame.arm_length)
        self.battery = Battery(cfg.battery) if cfg.battery.enabled else None

    @property
    def state(self) -> RigidBodyState:
        return self.body.state

    @property
    def weight(self) -> float:
        return self.cfg.frame.mass * self.cfg.sim.gravity

    def reset(self, state: RigidBodyState | None = None, motor_omega=None) -> None:
        self.body.reset(state)
        self.motors.reset(motor_omega)
        if self.battery is not None:
            self.battery.reset()
            self.motors.speed_factor = self.battery.speed_factor

    def step(self, dt: float, motor_command, density_ratio: float = 1.0,
             force_world=None, torque_body_extra=None, thrust_factor: float = 1.0) -> None:
        """Advance one physics step.

        motor_command:     4 values in [0, 1]
        density_ratio:     rho / rho0 at the drone's altitude (scales rotor thrust/torque)
        thrust_factor:     extra rotor-thrust multiplier (ground effect)
        force_world:       external world-frame force such as drag, N
        torque_body_extra: external body-frame torque such as aerodynamic damping, N*m
        """
        if self.body.crashed:
            motor_command = np.zeros(self.motors.count)  # prop strike: rotors stop on impact
        self.motors.step(dt, motor_command)
        if self.battery is not None:
            self.battery.step(dt, self.motors.mechanical_power(density_ratio))
            self.motors.speed_factor = self.battery.speed_factor
        force, torque = self.motors.wrench(density_ratio, thrust_factor)
        if torque_body_extra is not None:
            torque = torque + np.asarray(torque_body_extra, dtype=float)
        self.body.step(dt, force_body=force, torque_body=torque, force_world=force_world)
