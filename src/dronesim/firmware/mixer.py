"""Mixer: desired collective thrust + body torques -> per-motor commands.

Works in physical units: the allocation matrix maps per-motor thrust to
[total thrust, roll torque, pitch torque, yaw torque]; its (pseudo-)inverse gives the motor
thrusts for a desired wrench. Thrust is then turned into a command with the motor's static
curve T = T_max * u^2.

When the motors can't deliver everything, priorities are (highest first):
roll/pitch torque > yaw torque > collective thrust. Keeping the drone upright matters more
than climbing or turning.
"""

from __future__ import annotations

import numpy as np

from dronesim.firmware.params import AirframeParams


class Mixer:
    def __init__(self, airframe: AirframeParams, idle_command: float = 0.0) -> None:
        self.af = airframe
        x, y = airframe.motor_xy[:, 0], airframe.motor_xy[:, 1]
        # Rows: total thrust, roll torque (y*T), pitch torque (-x*T), yaw torque (-spin*k*T).
        self.allocation = np.vstack([np.ones_like(x), y, -x, -airframe.motor_spin * airframe.torque_per_thrust])
        inv = np.linalg.pinv(self.allocation)
        self._collective = inv[:, 0]
        self._roll_pitch = inv[:, 1:3]
        self._yaw = inv[:, 3]
        self.t_max = airframe.max_thrust_per_motor
        self.t_min = self.t_max * idle_command**2
        self.saturated = False

    def thrusts(self, collective: float, torque: np.ndarray) -> np.ndarray:
        rp = self._roll_pitch @ torque[:2]
        yaw = self._yaw * torque[2]
        span = self.t_max - self.t_min
        self.saturated = False

        def spread(v: np.ndarray) -> float:
            return float(v.max() - v.min())

        # 1) Roll/pitch alone too big for the motor range: scale them down, drop yaw.
        if spread(rp) > span:
            rp *= span / spread(rp)
            yaw[:] = 0.0
            self.saturated = True
        # 2) Then fit as much yaw as the remaining range allows (bisection on the yaw scale).
        elif spread(rp + yaw) > span:
            lo, hi = 0.0, 1.0
            for _ in range(20):
                mid = 0.5 * (lo + hi)
                lo, hi = (mid, hi) if spread(rp + mid * yaw) <= span else (lo, mid)
            yaw *= lo
            self.saturated = True
        diff = rp + yaw
        # 3) Shift the collective so every motor stays within [t_min, t_max].
        base = self._collective * collective
        offset_lo = (self.t_min - (base + diff)).max()
        offset_hi = (self.t_max - (base + diff)).min()
        offset = min(max(0.0, offset_lo), offset_hi) if offset_lo <= offset_hi else offset_lo
        if offset != 0.0:
            self.saturated = True
        return np.clip(base + diff + offset, self.t_min, self.t_max)

    def commands(self, collective: float, torque: np.ndarray) -> np.ndarray:
        """Motor commands in [0, 1] for desired total thrust (N) and body torque (N*m)."""
        return np.sqrt(self.thrusts(collective, np.asarray(torque, dtype=float)) / self.t_max)
