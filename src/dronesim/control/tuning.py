"""Live tuning: a list of adjustable parameters for the running sim (no UI toolkit here).

The viewer shows the panel and maps keys to `select_next()` / `adjust(+1 | -1)`.
Parameters reach into the live objects - the environment (wind, gusts), the motors (fault
injection) and the flight controller's gains - so changes take effect on the next tick.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, replace

import numpy as np


@dataclass
class Param:
    name: str
    get: Callable[[], float]
    set: Callable[[float], None]
    step: float
    low: float
    high: float
    unit: str = ""

    def nudge(self, direction: int) -> float:
        value = float(np.clip(round(self.get() + direction * self.step, 6), self.low, self.high))
        self.set(value)
        return value


class TuningPanel:
    def __init__(self, params: list[Param]) -> None:
        self.params = params
        self.index = 0
        self.visible = False

    @property
    def selected(self) -> Param:
        return self.params[self.index]

    def select_next(self, direction: int = 1) -> None:
        self.index = (self.index + direction) % len(self.params)

    def adjust(self, direction: int) -> float:
        return self.selected.nudge(direction)

    def lines(self) -> list[str]:
        out = []
        for i, p in enumerate(self.params):
            marker = ">" if i == self.index else " "
            out.append(f"{marker} {p.name:<16s}{p.get():8.2f} {p.unit}")
        return out


def build_tuning_params(world, fc=None) -> list[Param]:
    """Parameters for a PhysicsWorld and (optionally) a FlightController."""
    wind, motors = world.env.wind, world.drone.motors

    def wind_axis(i):
        def setter(v):
            wind.steady[i] = v
        return setter

    def set_gusts(v):
        wind.gust_intensity = v

    params = [
        Param("wind east", lambda: float(wind.steady[0]), wind_axis(0), 1.0, -15.0, 15.0, "m/s"),
        Param("wind north", lambda: float(wind.steady[1]), wind_axis(1), 1.0, -15.0, 15.0, "m/s"),
        Param("gusts", lambda: float(wind.gust_intensity), set_gusts, 0.5, 0.0, 5.0, "m/s"),
    ]

    def health(i):
        def setter(v):
            motors.health[i] = v
        return setter

    for i in range(motors.count):
        params.append(Param(f"M{i + 1} health", (lambda i=i: float(motors.health[i])), health(i),
                            0.05, 0.0, 1.0, "x"))

    if fc is not None:
        def rate_kp_get():
            return fc.rate_pids[0].gains.kp

        def rate_kp_set(v):
            for pid in fc.rate_pids[:2]:
                pid.gains = replace(pid.gains, kp=v)

        def angle_get():
            return float(fc.angle_p[0])

        def angle_set(v):
            fc.angle_p[:2] = v

        def vel_get():
            return fc.vel_pids[0].gains.kp

        def vel_set(v):
            for pid in fc.vel_pids[:2]:
                pid.gains = replace(pid.gains, kp=v)

        params += [
            Param("rate P (r/p)", rate_kp_get, rate_kp_set, 2.0, 0.0, 80.0, "1/s"),
            Param("angle P (r/p)", angle_get, angle_set, 0.5, 0.0, 20.0, "1/s"),
            Param("velocity P (xy)", vel_get, vel_set, 0.25, 0.0, 8.0, "1/s"),
        ]
    return params
