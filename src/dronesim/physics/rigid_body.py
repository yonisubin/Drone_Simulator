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
        self._inertia = tuple(float(v) for v in frame.inertia)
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
        """State derivative for a packed state vector (array form of `_derivative_floats`)."""
        return np.array(self._derivative_floats(*x.tolist()[3:], force_body.tolist(), torque_body.tolist(),
                                                force_world.tolist()))

    def _derivative_floats(self, vx, vy, vz, w, x, y, z, p, q, r, force_body, torque_body, force_world):
        """d/dt of (position, velocity, quaternion, body rates).

        Written out in plain floats: this runs 4 times per physics tick, and numpy's overhead on
        3-element arrays would dominate the whole simulation.
        """
        fx, fy, fz = force_body
        tx, ty, tz = torque_body
        wx, wy, wz = force_world
        ix, iy, iz = self._inertia
        m = self.mass
        # accel = (R(q) @ force_body + force_world) / m - g
        ax = ((1 - 2 * (y * y + z * z)) * fx + 2 * (x * y - w * z) * fy + 2 * (x * z + w * y) * fz + wx) / m
        ay = (2 * (x * y + w * z) * fx + (1 - 2 * (x * x + z * z)) * fy + 2 * (y * z - w * x) * fz + wy) / m
        az = (2 * (x * z - w * y) * fx + 2 * (y * z + w * x) * fy + (1 - 2 * (x * x + y * y)) * fz + wz) / m
        return (
            vx, vy, vz,
            ax, ay, az - self.gravity,
            # q_dot = 1/2 q * (0, omega)
            0.5 * (-x * p - y * q - z * r),
            0.5 * (w * p + y * r - z * q),
            0.5 * (w * q - x * r + z * p),
            0.5 * (w * r + x * q - y * p),
            # Euler's rotation equation with diagonal inertia: I w' = tau - w x (I w)
            (tx - (iz - iy) * q * r) / ix,
            (ty - (ix - iz) * r * p) / iy,
            (tz - (iy - ix) * p * q) / iz,
        )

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

        x0 = self.state.pack().tolist()
        prev_xy = np.array(x0[0:2])
        forces = f_b.tolist(), t_b.tolist(), f_w.tolist()
        half = 0.5 * dt
        k1 = self._derivative_floats(*x0[3:], *forces)
        k2 = self._derivative_floats(*[x + half * k for x, k in zip(x0[3:], k1[3:])], *forces)
        k3 = self._derivative_floats(*[x + half * k for x, k in zip(x0[3:], k2[3:])], *forces)
        k4 = self._derivative_floats(*[x + dt * k for x, k in zip(x0[3:], k3[3:])], *forces)
        sixth = dt / 6.0
        x = np.array([a + sixth * (b + 2 * c + 2 * d + e) for a, b, c, d, e in zip(x0, k1, k2, k3, k4)])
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
