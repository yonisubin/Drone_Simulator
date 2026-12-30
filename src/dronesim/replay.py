"""Replay a recorded flight (telemetry CSV) in the 3D viewer.

`ReplaySimulation` is a Simulation whose run() writes the recorded state (interpolated to
the physics tick) into the world instead of integrating physics, so the viewer, HUD, pause,
slow motion and reset all work unchanged.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

from dronesim.config import DroneConfig
from dronesim.math3d import quat_from_euler
from dronesim.physics import RigidBodyState
from dronesim.sim import Simulation, TimedCommandSequence
from dronesim.telemetry import load_telemetry


class ReplaySimulation(Simulation):
    def __init__(self, cfg: DroneConfig, csv_path: str | Path) -> None:
        self.data = load_telemetry(csv_path)
        self.path = Path(csv_path)
        self.duration = float(self.data["t"][-1])
        # Orientation is interpolated as quaternions (not Euler angles), so +179 -> -179 deg in
        # roll during a flip, or in heading, doesn't swing the long way round.
        d = self.data
        self._quats = np.array([quat_from_euler(*np.radians([r, p, y]))
                                for r, p, y in zip(d["roll"], d["pitch"], d["yaw"])])
        super().__init__(cfg, TimedCommandSequence([(1.0, [0.0] * 4)]), self._state_at(0.0))

    def _interp(self, key: str, t: float) -> float:
        return float(np.interp(t, self.data["t"], self.data[key]))

    def _quat_at(self, t: float) -> np.ndarray:
        times = self.data["t"]
        i = int(np.clip(np.searchsorted(times, t, side="right") - 1, 0, len(times) - 1))
        if i >= len(times) - 1:
            return self._quats[-1]
        f = (t - times[i]) / (times[i + 1] - times[i])
        q0, q1 = self._quats[i], self._quats[i + 1]
        if q0 @ q1 < 0:
            q1 = -q1  # same rotation, shorter path
        q = (1 - f) * q0 + f * q1
        return q / np.linalg.norm(q)

    def _state_at(self, t: float) -> RigidBodyState:
        get = self._interp
        return RigidBodyState(position=np.array([get("x", t), get("y", t), get("z", t)]),
                              velocity=np.array([get("vx", t), get("vy", t), get("vz", t)]),
                              quat=self._quat_at(t))

    def step_label(self) -> str:
        i = int(np.searchsorted(self.data["t"], self.world.time, side="right")) - 1
        return str(self.data["step"][max(i, 0)])

    @property
    def finished(self) -> bool:
        return self.world.time >= self.duration

    def run(self, ticks: int) -> None:
        if ticks <= 0:
            return
        world = self.world
        t = min(world.time + ticks * world.dt, self.duration)
        s = self._state_at(t)
        body = world.drone.body
        body.state = s
        body.on_ground = s.position[2] <= 0.0
        body.crashed = self._interp("crashed", t) > 0.5
        rpm = np.array([self._interp(f"rpm{i + 1}", t) for i in range(4)])
        world.drone.motors.omega = rpm * 2.0 * np.pi / 60.0
        self.motor_command = np.array([self._interp(f"cmd{i + 1}", t) for i in range(4)])
        world.time = t
        world.sample_environment()
        world.wind = np.array([self._interp(f"wind_{a}", t) for a in "xyz"])
        self.steps += ticks
        if self.finished:
            self.paused = True


class ReplayPilotUI:
    """PilotUI for replays: shows progress and the mission step that was running."""

    def __init__(self, sim: ReplaySimulation) -> None:
        self.sim = sim

    @property
    def mode_name(self) -> str:
        return f"REPLAY {self.sim.path.name}" + ("  (end - Backspace to restart)" if self.sim.finished else "")

    def help_text(self) -> str:
        return "Playing back a recording (no physics); Backspace restarts it"

    def info_lines(self) -> list[str]:
        lines = [f"replay  {self.sim.time:6.1f} / {self.sim.duration:.1f} s"]
        label = self.sim.step_label()
        if label:
            lines.append(f"step    {label}")
        return lines

    def on_key(self, key: str) -> None:
        if key == "backspace":
            self.sim.paused = False

    def watched_keys(self) -> set[str]:
        return set()

    def set_held(self, keys) -> None:
        pass
