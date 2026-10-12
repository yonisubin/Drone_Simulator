"""Hardware abstraction layer: the data that crosses the boundary between the simulated
hardware (physics side) and the flight-controller firmware.

The firmware only ever sees `SensorReadings` and only ever produces motor commands in [0, 1].
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class SensorReadings:
    t: float                                   # s, firmware clock
    gyro: np.ndarray                           # rad/s, body frame
    accel: np.ndarray                          # m/s^2, body frame specific force (reads +g up at rest)
    baro_altitude: float | None = None         # m above sea level, when a new sample is ready
    mag_heading: float | None = None           # rad, yaw (ENU: 0 = east, CCW positive)
    gps_position: np.ndarray | None = None     # m, local ENU relative to a fixed datum
    gps_velocity: np.ndarray | None = None     # m/s, ENU
