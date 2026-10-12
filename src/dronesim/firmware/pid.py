"""PID controller as found in flight-controller firmware.

- Derivative on measurement (no derivative kick on setpoint steps), low-pass filtered.
- Integrator clamped to +/- i_limit (in output units) and frozen while the output is
  saturated in the direction that would wind it up further (conditional integration).
"""

from __future__ import annotations

import math

from dronesim.config import PidGains


class Pid:
    def __init__(self, gains: PidGains, d_filter_hz: float = 40.0,
                 output_limit: float = math.inf) -> None:
        self.gains = gains
        self.d_filter_hz = d_filter_hz
        self.output_limit = output_limit
        self.reset()

    def reset(self, integral: float = 0.0) -> None:
        self.integral = integral
        self._prev_measurement: float | None = None
        self._d_filtered = 0.0

    def update(self, setpoint: float, measurement: float, dt: float, feedforward: float = 0.0) -> float:
        g = self.gains
        error = setpoint - measurement

        if self._prev_measurement is None:
            d_raw = 0.0
        else:
            d_raw = -(measurement - self._prev_measurement) / dt
        self._prev_measurement = measurement
        alpha = dt / (dt + 1.0 / (2.0 * math.pi * self.d_filter_hz))
        self._d_filtered += alpha * (d_raw - self._d_filtered)

        unclamped = feedforward + g.kp * error + self.integral + g.kd * self._d_filtered
        output = max(-self.output_limit, min(self.output_limit, unclamped))

        saturated_same_way = (output != unclamped) and (error * unclamped > 0)
        if not saturated_same_way:
            self.integral = max(-g.i_limit, min(g.i_limit, self.integral + g.ki * error * dt))
        return output
