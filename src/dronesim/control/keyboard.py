"""Keyboard pilot input, independent of the UI toolkit.

The viewer feeds this module two things each frame:
- `on_key(key)` for discrete presses (arm, select motor, hover preset), and
- `set_held(keys)` with the set of currently held key names (continuous adjustments).
Continuous adjustments are integrated in `tick()` at the control rate in *sim* time, so they
respect pause and slow motion.

RAW mode sends the pilot's motor commands straight to the ESCs, bypassing any flight
controller, so you feel how unstable an uncontrolled quadcopter is.
"""

from __future__ import annotations

from collections.abc import Callable, Iterable
from dataclasses import dataclass

import numpy as np

SHIFT_KEYS = ("shift", "left shift", "right shift")
CONTROL_KEYS = ("control", "left control", "right control")


@dataclass(frozen=True)
class RawKeymap:
    motor_up: tuple[str, ...] = ("q", "w", "e", "r")      # one key per motor, M1..M4
    motor_down: tuple[str, ...] = ("a", "s", "d", "f")
    collective_up: tuple[str, ...] = ("space",)
    collective_down: tuple[str, ...] = SHIFT_KEYS
    select: tuple[str, ...] = ("1", "2", "3", "4")
    selected_up: tuple[str, ...] = ("up arrow",)
    selected_down: tuple[str, ...] = ("down arrow",)
    fine: tuple[str, ...] = CONTROL_KEYS                  # hold for 5x finer adjustments
    arm: str = "x"
    hover: str = "h"
    zero: str = "z"


class RawKeyboardControl:
    """Per-motor throttle from the keyboard. Implements the sim's CommandSource protocol."""

    def __init__(self, motor_labels: list[str], hover_command: Callable[[], float] | None = None,
                 keymap: RawKeymap = RawKeymap(), motor_rate: float = 0.15,
                 collective_rate: float = 0.3, fine_factor: float = 0.2) -> None:
        self.labels = motor_labels
        self.count = len(motor_labels)
        self.hover_command = hover_command
        self.keymap = keymap
        self.motor_rate = motor_rate              # command units per second per motor key
        self.collective_rate = collective_rate    # command units per second for all motors
        self.fine_factor = fine_factor
        self.held: set[str] = set()
        self.reset()

    def reset(self) -> None:
        self.armed = False
        self.commands = np.zeros(self.count)
        self.selected = 0

    # --- input from the UI -------------------------------------------------------------------

    def set_held(self, keys: Iterable[str]) -> None:
        self.held = set(keys)

    def watched_keys(self) -> set[str]:
        """Every key name whose held state matters (the UI polls these)."""
        k = self.keymap
        return {*k.motor_up, *k.motor_down, *k.collective_up, *k.collective_down,
                *k.selected_up, *k.selected_down, *k.fine}

    def on_key(self, key: str) -> None:
        k = self.keymap
        if key == k.arm:
            self.armed = not self.armed
            self.commands[:] = 0.0  # always (dis)arm at zero throttle, like a real FC
        elif key in k.select and k.select.index(key) < self.count:
            self.selected = k.select.index(key)
        elif key == k.zero:
            self.commands[:] = 0.0
        elif key == k.hover and self.armed and self.hover_command is not None:
            self.commands[:] = self.hover_command()

    # --- CommandSource -----------------------------------------------------------------------

    def _is_held(self, keys: Iterable[str]) -> bool:
        return any(key in self.held for key in keys)

    def tick(self, t: float, dt: float, sensors=None) -> np.ndarray:
        if not self.armed:
            return np.zeros(self.count)
        k = self.keymap
        scale = self.fine_factor if self._is_held(k.fine) else 1.0
        delta = np.zeros(self.count)
        for i in range(self.count):
            if i < len(k.motor_up) and k.motor_up[i] in self.held:
                delta[i] += self.motor_rate
            if i < len(k.motor_down) and k.motor_down[i] in self.held:
                delta[i] -= self.motor_rate
        if self._is_held(k.selected_up):
            delta[self.selected] += self.motor_rate
        if self._is_held(k.selected_down):
            delta[self.selected] -= self.motor_rate
        if self._is_held(k.collective_up):
            delta += self.collective_rate
        if self._is_held(k.collective_down):
            delta -= self.collective_rate
        self.commands = np.clip(self.commands + delta * scale * dt, 0.0, 1.0)
        return self.commands.copy()

    # --- display -----------------------------------------------------------------------------

    @property
    def mode_name(self) -> str:
        return "RAW motors  " + ("ARMED" if self.armed else "DISARMED (X to arm)")

    def info_lines(self) -> list[str]:
        cmds = " ".join(f"{c * 100:5.1f}" for c in self.commands)
        return [f"select  M{self.selected + 1} {self.labels[self.selected]}", f"cmd %  {cmds}"]

    def help_text(self) -> str:
        k = self.keymap
        pairs = "  ".join(f"M{i + 1} {self.labels[i]} {k.motor_up[i].upper()}/{k.motor_down[i].upper()}"
                          for i in range(min(self.count, len(k.motor_up))))
        return (f"X arm | H hover | Z zero | Space/Shift all up/down | Ctrl fine\n"
                f"{pairs} | 1-{self.count} select + Up/Down")
