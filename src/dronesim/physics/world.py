"""Physics world: the drone flying through its environment.

One `step(motor_command)` advances the whole physical world by one physics tick (cfg.sim.dt):
gusts evolve, the drone's altitude determines air density and gravity, drag is computed from
airspeed, rotors gain thrust close to the ground (ground effect), and the drone (motors +
rigid body) is integrated.
"""

from __future__ import annotations

import numpy as np

from dronesim.config import DroneConfig
from dronesim.physics.drone import DronePhysics
from dronesim.physics.environment import Environment
from dronesim.physics.rigid_body import RigidBodyState


class PhysicsWorld:
    def __init__(self, cfg: DroneConfig, state: RigidBodyState | None = None,
                 seed: int | None = None) -> None:
        self.cfg = cfg
        self.dt = cfg.sim.dt
        self.drone = DronePhysics(cfg, state)
        self.env = Environment(cfg.environment, cfg.aero, cfg.sim.gravity, seed)
        self.time = 0.0
        self._sample_environment()

    def reset(self, state: RigidBodyState | None = None, motor_omega=None) -> None:
        self.drone.reset(state, motor_omega)
        self.time = 0.0
        self._sample_environment()

    def _sample_environment(self) -> None:
        """Environment values at the drone's current position (also exposed for HUD/telemetry)."""
        height = self.drone.state.position[2]
        self.density = self.env.density(height)
        self.density_ratio = self.env.density_ratio(height)
        self.gravity = self.env.gravity(height)
        self.wind = self.env.wind.velocity(height)
        self.ground_effect = self._ground_effect(height)

    def _ground_effect(self, height: float) -> float:
        """Cheeseman-Bennett thrust multiplier 1 / (1 - (R / 4h)^2), h = rotor height, capped."""
        aero = self.cfg.aero
        if not aero.ground_effect:
            return 1.0
        h = height + aero.rotor_height
        ratio = (aero.rotor_radius / (4.0 * h)) ** 2 if h > 0 else 1.0
        return aero.ground_effect_max if ratio >= 1.0 else min(aero.ground_effect_max, 1.0 / (1.0 - ratio))

    def step(self, motor_command) -> None:
        self.env.wind.update(self.dt)
        self._sample_environment()
        s = self.drone.state
        drag = self.env.drag_force(s.velocity, self.wind, self.density)
        damping = self.env.damping_torque(s.omega, self.density_ratio)
        self.drone.body.gravity = self.gravity
        self.drone.step(self.dt, motor_command, self.density_ratio,
                        force_world=drag, torque_body_extra=damping, thrust_factor=self.ground_effect)
        self.time += self.dt

    def hover_command(self) -> float:
        """Equal motor command that balances weight at the drone's current altitude."""
        return self.drone.motors.hover_command(self.drone.cfg.frame.mass * self.gravity,
                                               self.density_ratio)

    @property
    def airspeed(self) -> float:
        return float(np.linalg.norm(self.drone.state.velocity - self.wind))
