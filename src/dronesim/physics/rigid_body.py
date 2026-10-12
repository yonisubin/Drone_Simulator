"""6-DOF rigid-body dynamics of the drone airframe, with a simple ground model.

The body is integrated with RK4 at the physics rate. Forces/torques passed to `step()` are
held constant over the step (zero-order hold), like motor commands from a real controller.

Ground is the plane z = 0 and the drone touches it at its center of mass (point contact).
`position[2]` is height above ground; absolute altitude is added by the environment.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from dronesim.config import FrameConfig, GroundConfig
from dronesim.math3d import (
    IDENTITY_QUAT,
    quat_derivative,
    quat_normalize,
    quat_to_rotmat,
    tilt_angle,
)


def _zeros3() -> np.ndarray:
    return np.zeros(3)


@dataclass
class RigidBodyState:
    position: np.ndarray = field(default_factory=_zeros3)       # world, m
    velocity: np.ndarray = field(default_factory=_zeros3)       # world, m/s
    quat: np.ndarray = field(default_factory=IDENTITY_QUAT.copy)  # body -> world
    omega: np.ndarray = field(default_factory=_zeros3)          # body, rad/s

    def copy(self) -> RigidBodyState:
        return RigidBodyState(self.position.copy(), self.velocity.copy(),
                              self.quat.copy(), self.omega.copy())

    def pack(self) -> np.ndarray:
        return np.concatenate([self.position, self.velocity, self.quat, self.omega])

    @classmethod
    def unpack(cls, x: np.ndarray) -> RigidBodyState:
        return cls(x[0:3].copy(), x[3:6].copy(), x[6:10].copy(), x[10:13].copy())


class RigidBody:
    def __init__(self, frame: FrameConfig, ground: GroundConfig, gravity: float,
                 state: RigidBodyState | None = None) -> None:
        self.mass = frame.mass
        self.inertia = np.array(frame.inertia)
        self.inertia_inv = 1.0 / self.inertia
        self.gravity = gravity
        self.ground = ground
        self._crash_tilt = np.radians(ground.crash_tilt_deg)
        self.reset(state)

    def reset(self, state: RigidBodyState | None = None) -> None:
        self.state = state.copy() if state is not None else RigidBodyState()
        self.on_ground = self.state.position[2] <= 0.0
        self.crashed = False
        self.last_impact_speed = 0.0

    def _derivative(self, x: np.ndarray, force_body: np.ndarray, torque_body: np.ndarray,
                    force_world: np.ndarray) -> np.ndarray:
        vel, quat, omega = x[3:6], x[6:10], x[10:13]
        rot = quat_to_rotmat(quat)
        accel = (rot @ force_body + force_world) / self.mass
        accel[2] -= self.gravity
        # Euler's rotation equation with diagonal inertia: I w' = tau - w x (I w)
        omega_dot = self.inertia_inv * (torque_body - np.cross(omega, self.inertia * omega))
        return np.concatenate([vel, accel, quat_derivative(quat, omega), omega_dot])

    def step(self, dt: float, force_body=None, torque_body=None, force_world=None) -> None:
        """Advance the body by dt seconds.

        force_body:  force in the body frame (e.g. total rotor thrust along +z), N
        torque_body: torque in the body frame, N*m
        force_world: extra world-frame force (e.g. aerodynamic drag), N. Gravity is added here.
        """
        if self.crashed:
            return
        f_b = np.zeros(3) if force_body is None else np.asarray(force_body, dtype=float)
        t_b = np.zeros(3) if torque_body is None else np.asarray(torque_body, dtype=float)
        f_w = np.zeros(3) if force_world is None else np.asarray(force_world, dtype=float)

        x = self.state.pack()
        prev_xy = x[0:2].copy()
        k1 = self._derivative(x, f_b, t_b, f_w)
        k2 = self._derivative(x + 0.5 * dt * k1, f_b, t_b, f_w)
        k3 = self._derivative(x + 0.5 * dt * k2, f_b, t_b, f_w)
        k4 = self._derivative(x + dt * k3, f_b, t_b, f_w)
        x = x + (dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)
        x[6:10] = quat_normalize(x[6:10])
        self.state = RigidBodyState.unpack(x)

        self._resolve_ground(dt, f_b, f_w, prev_xy)

    def _resolve_ground(self, dt: float, force_body: np.ndarray, force_world: np.ndarray,
                        prev_xy: np.ndarray) -> None:
        s = self.state
        if s.position[2] > 0.0:
            self.on_ground = False
            return

        tilt = tilt_angle(s.quat)
        was_on_ground = self.on_ground
        if not was_on_ground:  # new touchdown
            self.last_impact_speed = max(0.0, -s.velocity[2])
            if self.last_impact_speed > self.ground.crash_speed:
                self._crash()
                return
        if tilt > self._crash_tilt:
            self._crash()
            return

        self.on_ground = True
        s.position[2] = 0.0
        s.velocity[2] = max(0.0, s.velocity[2])

        # Coulomb friction on horizontal sliding, proportional to the normal force.
        applied_z = (quat_to_rotmat(s.quat) @ force_body + force_world)[2]
        normal = max(0.0, self.mass * self.gravity - applied_z)
        v_h = s.velocity[:2]
        speed = np.linalg.norm(v_h)
        max_dv = self.ground.friction * normal / self.mass * dt
        if speed <= max_dv:
            # Static friction holds: no sliding this step, undo the integrator's tiny creep.
            s.velocity[:2] = 0.0
            if was_on_ground:
                s.position[:2] = prev_xy
        else:
            s.velocity[:2] = v_h * (1.0 - max_dv / speed)

        s.omega *= np.exp(-self.ground.angular_damping * dt)

    def _crash(self) -> None:
        self.crashed = True
        self.on_ground = True
        self.state.position[2] = 0.0
        self.state.velocity[:] = 0.0
        self.state.omega[:] = 0.0
