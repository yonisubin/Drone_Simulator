"""Ursina 3D viewer. Reads simulation state for display only; physics timing lives in sim.py."""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from pathlib import Path

import numpy as np
from panda3d.core import Filename, Point3, Vec3
from ursina import (
    Entity,
    Mesh,
    Sky,
    Ursina,
    application,
    camera,
    color,
    held_keys,
    mouse,
    time,
    window,
)

from dronesim.math3d import quat_to_euler
from dronesim.sim import Simulation
from dronesim.viz.drone_model import DroneModel, disc_mesh, set_local_transform
from dronesim.viz.hud import Hud
from dronesim.viz.transforms import to_ursina

TRAIL_POINTS = 600          # ~30 s of history
TRAIL_INTERVAL = 0.05       # s between trail samples (sim time)
WIND_ARROW_SCALE = 0.4      # m of arrow per m/s of wind
GROUND_SIZE = 500.0         # m
POLE_POSITION = (3.0, 4.0)  # m, ENU

BASE_HELP = "C camera | right-drag orbit | scroll zoom | P pause | +/- speed | Backspace reset | Esc quit"


class CameraRig:
    """Chase camera behind the drone, or a free orbit around it (mouse controlled)."""

    MODES = ("chase", "orbit")

    def __init__(self) -> None:
        self.mode = "chase"
        self.distance = 4.0
        self.azimuth = np.pi      # rad, ENU: angle of camera position around the target
        self.elevation = np.radians(20)

    def toggle(self) -> None:
        self.mode = self.MODES[(self.MODES.index(self.mode) + 1) % len(self.MODES)]

    def zoom(self, factor: float) -> None:
        self.distance = float(np.clip(self.distance * factor, 1.0, 200.0))

    def update(self, target: np.ndarray, yaw: float, dt: float) -> None:
        if self.mode == "chase":
            # Swing smoothly to sit behind the drone's nose.
            desired = yaw + np.pi
            err = (desired - self.azimuth + np.pi) % (2 * np.pi) - np.pi
            self.azimuth += err * min(1.0, 3.0 * dt)
        if held_keys["right mouse"]:
            self.azimuth -= mouse.velocity[0] * 6.0
            self.elevation = float(np.clip(self.elevation - mouse.velocity[1] * 4.0,
                                           np.radians(-10), np.radians(85)))
        ce = np.cos(self.elevation)
        offset = self.distance * np.array([ce * np.cos(self.azimuth), ce * np.sin(self.azimuth),
                                           np.sin(self.elevation)])
        pos = target + offset
        pos[2] = max(pos[2], 0.15)  # stay above the ground
        camera.position = to_ursina(pos)
        camera.lookAt(Point3(*to_ursina(target)), Vec3(0, 1, 0))


class LineEntity(Entity):
    """Dynamic polyline in world space (physics coordinates)."""

    def __init__(self, line_color, thickness: float = 2.0, **kwargs) -> None:
        super().__init__(model=Mesh(vertices=[(0, 0, 0), (0, 0, 0)], mode="line",
                                    thickness=thickness, static=False),
                         color=line_color, **kwargs)

    def set_points(self, points) -> None:
        if len(points) < 2:
            points = [points[0], points[0]] if points else [(0, 0, 0), (0, 0, 0)]
        self.model.vertices = [to_ursina(p) for p in points]
        self.model.generate()


class DroneViewer(Entity):
    """Per-frame driver: advances the sim, then syncs all visuals to the new state."""

    def __init__(self, sim: Simulation, mode_name: str, help_text: str = "",
                 on_key: Callable[[str], None] | None = None,
                 auto_exit: float | None = None, screenshot: Path | None = None) -> None:
        super().__init__()
        self.sim = sim
        cfg = sim.cfg
        Sky()
        ground = Entity(model="plane", texture="white_cube", color=color.rgb32(110, 140, 100),
                        texture_scale=(GROUND_SIZE / 2, GROUND_SIZE / 2))
        ground.scale = (GROUND_SIZE, 1, GROUND_SIZE)
        # Height pole beside the start point, with a marker every 5 m (red every 10 m).
        px, py = POLE_POSITION
        for z in range(5, 55, 5):
            mark = Entity(model="cube", color=color.white if z % 10 else color.red)
            set_local_transform(mark, translation=(px, py, z), scale=(0.3, 0.3, 0.05))
        pole = Entity(model="cube", color=color.light_gray)
        set_local_transform(pole, translation=(px, py, 25), scale=(0.06, 0.06, 50))

        self.shadow = Entity(model=disc_mesh(0.3), color=color.rgba32(0, 0, 0, 90), double_sided=True)
        self.drone = DroneModel(cfg)
        self.trail = LineEntity(color.rgba32(255, 220, 0, 200), thickness=2)
        self.wind_arrow = LineEntity(color.cyan, thickness=4)
        self.trail_points: deque = deque(maxlen=TRAIL_POINTS)
        self._next_trail_time = 0.0

        self.camera_rig = CameraRig()
        self.hud = Hud(sim, [f"M{i + 1}" for i in range(sim.world.drone.motors.count)])
        self.hud.mode_name = mode_name
        self.hud.help_text = (help_text + "\n" if help_text else "") + BASE_HELP
        self.on_key = on_key
        self.auto_exit = auto_exit
        self.screenshot = screenshot
        self.real_time = 0.0

    def reset(self) -> None:
        self.sim.reset()
        self.trail_points.clear()
        self._next_trail_time = 0.0

    def input(self, key: str) -> None:
        if key == "escape":
            application.quit()
        elif key == "c":
            self.camera_rig.toggle()
        elif key == "p":
            self.sim.paused = not self.sim.paused
        elif key in ("+", "=", "plus", "equals"):
            self.sim.time_scale = min(8.0, self.sim.time_scale * 2)
        elif key in ("-", "minus"):
            self.sim.time_scale = max(1 / 16, self.sim.time_scale / 2)
        elif key == "backspace":
            self.reset()
        elif key == "scroll up":
            self.camera_rig.zoom(0.9)
        elif key == "scroll down":
            self.camera_rig.zoom(1.1)
        if self.on_key is not None:
            self.on_key(key)

    def update(self) -> None:
        dt = time.dt
        self.real_time += dt
        sim_dt_before = self.sim.time
        self.sim.advance(dt)
        sim_dt = self.sim.time - sim_dt_before

        world = self.sim.world
        s = world.drone.state
        motors = world.drone.motors
        self.drone.sync(s.position, s.quat, motors.omega, motors.cfg.omega_max, sim_dt)
        set_local_transform(self.shadow, translation=(s.position[0], s.position[1], 0.01))

        if world.time >= self._next_trail_time or world.time < self._next_trail_time - TRAIL_INTERVAL:
            self.trail_points.append(s.position.copy())
            self._next_trail_time = world.time + TRAIL_INTERVAL
            self.trail.set_points(list(self.trail_points))
        anchor = s.position + np.array([0, 0, 0.5])
        self.wind_arrow.set_points([anchor, anchor + world.wind * WIND_ARROW_SCALE])

        _, _, yaw = quat_to_euler(s.quat)
        self.camera_rig.update(s.position, yaw, dt)
        self.hud.sync(self.camera_rig.mode)

        if self.auto_exit is not None and self.real_time >= self.auto_exit:
            print(f"auto-exit: real {self.real_time:.2f} s, sim {self.sim.time:.2f} s")
            if self.screenshot is not None:
                application.base.win.saveScreenshot(Filename.from_os_specific(str(self.screenshot)))
            application.quit()


def run_viewer(sim: Simulation, mode_name: str, help_text: str = "",
               on_key: Callable[[str], None] | None = None,
               auto_exit: float | None = None, screenshot: Path | None = None) -> None:
    app = Ursina(title="Drone Sim", development_mode=False, size=(1280, 720))
    window.color = color.rgb32(150, 190, 230)
    camera.fov = 70
    DroneViewer(sim, mode_name, help_text, on_key, auto_exit, screenshot)
    app.run()
