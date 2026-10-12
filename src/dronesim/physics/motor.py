"""Brushless motor + propeller model for all rotors of the airframe.

Each motor receives a command u in [0, 1] (what an MCU would send to the ESC as PWM/DShot).
The ESC/motor spins toward omega_target = u * omega_max with a first-order lag, which models
the finite spin-up/spin-down time of a real brushless motor.

Each rotor produces, scaled by air density relative to sea level (rho / rho0):
    thrust          T = k_thrust * omega^2      along body +z
    reaction torque Q = k_torque * omega^2      about body z, opposite to the rotor's spin
"""

from __future__ import annotations

import numpy as np

from dronesim.config import MotorConfig


class MotorArray:
    def __init__(self, cfg: MotorConfig, arm_length: float) -> None:
        self.cfg = cfg
        angles = np.radians([slot.angle_deg for slot in cfg.layout])
        # Rotor hub positions in the body frame (FLU), all in the z = 0 plane.
        self.positions = arm_length * np.column_stack([np.cos(angles), np.sin(angles), np.zeros(len(angles))])
        # +1 = rotor spins CCW seen from above (angular velocity along +z).
        self.spin = np.array([1.0 if slot.spin == "ccw" else -1.0 for slot in cfg.layout])
        self.count = len(cfg.layout)
        self.reset()

    def reset(self, omega: np.ndarray | None = None) -> None:
        self.omega = np.zeros(self.count) if omega is None else np.array(omega, dtype=float)
        self.command = np.zeros(self.count)

    def step(self, dt: float, command) -> None:
        """Advance rotor speeds toward the commanded speeds over dt (exact first-order solution)."""
        self.command = np.clip(np.asarray(command, dtype=float), 0.0, 1.0)
        target = self.command * self.cfg.omega_max
        self.omega += (target - self.omega) * (1.0 - np.exp(-dt / self.cfg.time_constant))

    def thrusts(self, density_ratio: float = 1.0) -> np.ndarray:
        """Per-rotor thrust in N."""
        return density_ratio * self.cfg.k_thrust * self.omega**2

    def wrench(self, density_ratio: float = 1.0) -> tuple[np.ndarray, np.ndarray]:
        """Total (force, torque) on the airframe in the body frame."""
        thrust = self.thrusts(density_ratio)
        force = np.array([0.0, 0.0, thrust.sum()])
        # Lever-arm torque r x (0, 0, T) = (y*T, -x*T, 0).
        torque = np.array([
            (self.positions[:, 1] * thrust).sum(),
            -(self.positions[:, 0] * thrust).sum(),
            # A rotor spinning CCW pushes the airframe CW (reaction torque).
            -(self.spin * density_ratio * self.cfg.k_torque * self.omega**2).sum(),
        ])
        return force, torque

    @property
    def rpm(self) -> np.ndarray:
        return self.omega * 60.0 / (2.0 * np.pi)

    def hover_command(self, weight: float, density_ratio: float = 1.0) -> float:
        """Equal command on all motors whose steady-state thrust balances `weight` (N)."""
        omega = np.sqrt(weight / (self.count * density_ratio * self.cfg.k_thrust))
        return float(omega / self.cfg.omega_max)
