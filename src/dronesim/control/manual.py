"""Manual flight from the keyboard, switchable between flight modes with M:

RAW       keys set each motor's command directly (RawKeyboardControl); no stabilization.
ANGLE     self-levelling: keys tilt the drone, release = level. Altitude and heading hold.
POSITION  keys command velocity relative to the drone's heading, release = stop and hold.

The flight controller's estimator runs in every mode (it is the same MCU), so switching
mid-flight works: stabilized modes take over from whatever the drone is doing; switching to
RAW starts from the FC's last motor output so nothing jumps.
"""

from __future__ import annotations

from collections.abc import Callable, Iterable
from dataclasses import dataclass

import numpy as np

from dronesim.control.keyboard import SHIFT_KEYS, RawKeyboardControl
from dronesim.firmware.flight_controller import FlightController, Setpoint
from dronesim.hal import SensorReadings

MODES = ("RAW", "ANGLE", "POSITION")


@dataclass(frozen=True)
class StickKeymap:
    forward: tuple[str, ...] = ("w", "up arrow")
    back: tuple[str, ...] = ("s", "down arrow")
    left: tuple[str, ...] = ("a", "left arrow")
    right: tuple[str, ...] = ("d", "right arrow")
    yaw_left: tuple[str, ...] = ("q",)
    yaw_right: tuple[str, ...] = ("e",)
    up: tuple[str, ...] = ("space",)
    down: tuple[str, ...] = SHIFT_KEYS
    mode: str = "m"
    arm: str = "x"


@dataclass(frozen=True)
class StickRates:
    tilt: float = np.radians(20.0)       # ANGLE: full stick tilt
    speed: float = 4.0                   # POSITION: full stick horizontal speed, m/s
    climb: float = 2.0                   # m/s
    yaw_rate: float = np.radians(90.0)   # rad/s


class ManualPilot:
    """CommandSource + PilotUI for keyboard flying in RAW / ANGLE / POSITION modes."""

    def __init__(self, fc: FlightController, motor_labels: list[str],
                 hover_command: Callable[[], float] | None = None, mode: str = "RAW",
                 keymap: StickKeymap = StickKeymap(), rates: StickRates = StickRates()) -> None:
        if mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}")
        self.fc = fc
        self.raw = RawKeyboardControl(motor_labels, hover_command)
        self.keymap = keymap
        self.rates = rates
        self.initial_mode = mode
        self.held: set[str] = set()
        self.reset()

    def reset(self) -> None:
        self.fc.reset()
        self.raw.reset()
        self.mode = self.initial_mode
        self.armed = False

    # --- PilotUI: input ----------------------------------------------------------------------

    def watched_keys(self) -> set[str]:
        k = self.keymap
        return self.raw.watched_keys() | {*k.forward, *k.back, *k.left, *k.right,
                                          *k.yaw_left, *k.yaw_right, *k.up, *k.down}

    def set_held(self, keys: Iterable[str]) -> None:
        self.held = set(keys)
        self.raw.set_held(self.held if self.mode == "RAW" else ())

    def on_key(self, key: str) -> None:
        k = self.keymap
        if key == k.arm:
            self._set_armed(not self.armed)
        elif key == k.mode:
            self.set_mode(MODES[(MODES.index(self.mode) + 1) % len(MODES)])
        elif self.mode == "RAW":
            self.raw.on_key(key)

    def _set_armed(self, armed: bool) -> None:
        self.armed = armed
        self.raw.armed = armed
        self.raw.commands[:] = 0.0
        if armed:
            self.fc.arm()
        else:
            self.fc.disarm()

    def set_mode(self, mode: str) -> None:
        if mode == self.mode:
            return
        if mode == "RAW":
            self.raw.commands = self.fc.motor_command.copy()  # bumpless hand-over
            self.raw.armed = self.armed
        elif self.mode == "RAW" and self.armed:
            self.fc.engage()
        self.mode = mode

    # --- CommandSource -----------------------------------------------------------------------

    def _axis(self, positive: tuple[str, ...], negative: tuple[str, ...]) -> float:
        return float(any(k in self.held for k in positive)) - float(any(k in self.held for k in negative))

    def _setpoint(self) -> Setpoint:
        k, r = self.keymap, self.rates
        forward = self._axis(k.forward, k.back)
        left = self._axis(k.left, k.right)
        sp = Setpoint(vertical="climb_rate", climb_rate=r.climb * self._axis(k.up, k.down),
                      heading="yaw_rate", yaw_rate=r.yaw_rate * self._axis(k.yaw_left, k.yaw_right))
        if self.mode == "ANGLE":
            # FLU: positive pitch = nose down (fly forward); positive roll = right side down.
            sp.horizontal, sp.pitch, sp.roll = "attitude", r.tilt * forward, -r.tilt * left
        else:
            yaw = self.fc.estimate.euler[2]
            c, s = np.cos(yaw), np.sin(yaw)
            sp.horizontal = "velocity"
            sp.velocity_xy = r.speed * np.array([c * forward - s * left, s * forward + c * left])
        return sp

    def tick(self, t: float, dt: float, sensors: SensorReadings) -> np.ndarray:
        self.fc.update_estimate(sensors, dt)
        if self.mode == "RAW":
            return self.raw.tick(t, dt)
        self.fc.setpoint = self._setpoint()
        return self.fc.control(dt)

    # --- PilotUI: display --------------------------------------------------------------------

    @property
    def mode_name(self) -> str:
        return f"{self.mode:8s} " + ("ARMED" if self.armed else "DISARMED (X to arm)")

    def info_lines(self) -> list[str]:
        if self.mode == "RAW":
            return self.raw.info_lines()
        fc, est = self.fc, self.fc.estimate
        if not self.armed:
            state = "-"
        elif fc.landed:
            state = "LANDED (Space: take off)" if fc.estimator.home_ready else "waiting for GPS home..."
        else:
            state = "FLYING"
        return [f"fc      {state}",
                f"est h   {est.position[2]:6.2f} m  hold {fc.hold_z:6.2f} m"]

    def help_text(self) -> str:
        if self.mode == "RAW":
            return "M mode | " + self.raw.help_text()
        move = "W/S/A/D tilt" if self.mode == "ANGLE" else "W/S/A/D move"
        return f"M mode | X arm | {move} | Q/E yaw | Space/Shift climb/descend | (arrows = WSAD)"
