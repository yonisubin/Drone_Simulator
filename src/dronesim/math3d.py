"""Quaternion and rotation helpers for the Python code; the C++ code has its own in firmware/math3d.hpp.

Conventions:
- Quaternions are numpy arrays [w, x, y, z], unit length, rotating body -> world.
- Body frame is FLU: x forward, y left, z up. World frame is ENU: x east, y north, z up.
- Euler angles are (roll, pitch, yaw) in the ZYX (yaw-pitch-roll) sequence, radians.
  With FLU axes, positive pitch rotates about +y (left), i.e. nose DOWN.
"""

from __future__ import annotations

import math

import numpy as np

IDENTITY_QUAT = np.array([1.0, 0.0, 0.0, 0.0])


def _floats(v):
    """Components as Python floats: arithmetic on them is several times faster than on numpy scalars."""
    return v.tolist() if isinstance(v, np.ndarray) else v


def quat_multiply(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, ax, ay, az = _floats(a)
    bw, bx, by, bz = _floats(b)
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ])


def quat_to_rotmat(q: np.ndarray) -> np.ndarray:
    """Rotation matrix R such that v_world = R @ v_body."""
    w, x, y, z = _floats(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def quat_from_axis_angle(axis, angle: float) -> np.ndarray:
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    half = 0.5 * angle
    return np.array([np.cos(half), *(np.sin(half) * axis)])


def quat_from_euler(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = np.cos(roll / 2), np.sin(roll / 2)
    cp, sp = np.cos(pitch / 2), np.sin(pitch / 2)
    cy, sy = np.cos(yaw / 2), np.sin(yaw / 2)
    return np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ])


def quat_to_euler(q: np.ndarray) -> tuple[float, float, float]:
    """Return (roll, pitch, yaw) in radians."""
    w, x, y, z = _floats(q)
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def tilt_angle(q: np.ndarray) -> float:
    """Angle in radians between the body z axis and world up (0 = level, pi = upside down)."""
    w, x, y, z = q
    body_z_world_z = 1 - 2 * (x * x + y * y)
    return float(np.arccos(np.clip(body_z_world_z, -1.0, 1.0)))


def quat_conjugate(q: np.ndarray) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]])


def wrap_angle(a: float) -> float:
    """Wrap to [-pi, pi)."""
    return float((a + np.pi) % (2 * np.pi) - np.pi)
