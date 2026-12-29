"""Ursina 3D viewer. Reads simulation state for display only; physics timing lives in sim.py."""

from __future__ import annotations

import atexit
from collections import deque
from collections.abc import Iterable
from pathlib import Path
from typing import Protocol

import numpy as np
from panda3d.core import Filename, Point3, Vec3
from ursina import (
    Entity,
    Mesh,
    Text,
    Ursina,
    application,
    camera,
    color,
    held_keys,
    mouse,
    time,
    window,
)

from dronesim.control.tuning import TuningPanel, build_tuning_params
from dronesim.math3d import quat_to_euler
from dronesim.sim import Simulation
from dronesim.telemetry import TelemetryRecorder
from dronesim.viz.drone_model import DroneModel, disc_mesh, set_local_transform
from dronesim.viz.hud import Backdrop, Hud
from dronesim.viz.terrain import Terrain
from dronesim.viz.transforms import to_ursina

TRAIL_POINTS = 600          # ~30 s of history
TRAIL_INTERVAL = 0.05       # s between trail samples (sim time)
WIND_ARROW_SCALE = 0.4      # m of arrow per m/s of wind
CLEAR_RADIUS = 100.0        # m around the start that is kept free of trees
POLE_POSITION = (3.0, 4.0)  # m, ENU

BASE_HELP = ("C camera | G grid | right-drag orbit | scroll zoom | P pause | +/- speed | Backspace reset | "
             "F1 tuning | Esc quit")
TUNING_HELP = "Tab next | [ ] or , . adjust | F1 hide"


class PilotUI(Protocol):
    """What the viewer needs from whatever is flying the drone (keyboard, mission, demo)."""

    mode_name: str

    def help_text(self) -> str: ...
    def info_lines(self) -> list[str]: ...
    def on_key(self, key: str) -> None: ...
    def watched_keys(self) -> set[str]: ...
    def set_held(self, keys: Iterable[str]) -> None: ...


class PassivePilotUI:
    """For non-interactive runs (demo, missions): just a label."""

    def __init__(self, mode_name: str) -> None:
        self.mode_name = mode_name

    def help_text(self) -> str:
        return ""

    def info_lines(self) -> list[str]:
        return []

    def on_key(self, key: str) -> None:
        pass

    def watched_keys(self) -> set[str]:
        return set()

    def set_held(self, keys: Iterable[str]) -> None:
        pass


class KeyScript:
    """Scripted key input for unattended runs, e.g. "0.5:x 1:+space 1.5:-space 2:h".

    Each token is TIME:KEY (tap), TIME:+KEY (start holding) or TIME:-KEY (release), with TIME
    in seconds of real (wall-clock) time since start. Keys with a space in their name are written
    with an underscore, e.g. "right_arrow".
    """

    def __init__(self, spec: str) -> None:
        self.events: list[tuple[float, str, str]] = []
        for token in spec.split():
            t, key = token.split(":", 1)
            action = "tap"
            if key[0] in "+-" and len(key) > 1:
                action, key = ("hold" if key[0] == "+" else "release"), key[1:]
            if len(key) > 1:
                key = key.replace("_", " ")
            self.events.append((float(t), action, key))
        self.events.sort(key=lambda e: e[0])
        self.held: set[str] = set()

    def due(self, now: float) -> list[str]:
        """Apply holds/releases up to `now`; return keys to tap."""
        taps = []
        while self.events and self.events[0][0] <= now:
            _, action, key = self.events.pop(0)
            if action == "tap":
                taps.append(key)
            elif action == "hold":
                self.held.add(key)
            else:
                self.held.discard(key)
        return taps


class CameraRig:
    """Chase camera behind the drone, or a free orbit around it (mouse controlled)."""

    MODES = ("chase", "orbit")

    def __init__(self) -> None:
        self.mode = "chase"
        self.distance = 4.0
        self.azimuth = np.pi      # rad, ENU: angle of camera position around the target
        self.elevation = np.radians(11)  # low enough to see the horizon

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


def open_window() -> Ursina:
    """Create the application window. Must run before any Entity is made."""
    app = Ursina(title="Drone Sim", development_mode=False, size=(1280, 720))
    window.color = color.rgb32(150, 190, 230)
    camera.fov = 70
    return app


def build_scene(pole=POLE_POSITION, center=(0.0, 0.0), clear_radius: float = CLEAR_RADIUS) -> Terrain:
    """Landscape, and a height pole with a marker every 5 m (red every 10 m)."""
    px, py = pole
    for z in range(5, 55, 5):
        mark = Entity(model="cube", color=color.white if z % 10 else color.red)
        set_local_transform(mark, translation=(px, py, z), scale=(0.3, 0.3, 0.05))
    post = Entity(model="cube", color=color.light_gray)
    set_local_transform(post, translation=(px, py, 25), scale=(0.06, 0.06, 50))
    return Terrain(center, clear_radius)


def handle_clock_key(clock, key: str) -> bool:
    """Pause and time-scale keys for a Simulation or FleetSimulation. True if the key was one."""
    if key == "p":
        clock.paused = not clock.paused
    elif key in ("+", "=", "plus", "equals"):
        clock.time_scale = min(8.0, clock.time_scale * 2)
    elif key in ("-", "minus"):
        clock.time_scale = max(1 / 16, clock.time_scale / 2)
    else:
        return False
    return True


def finish_auto_exit(real_time: float, sim_time: float, screenshot: Path | None) -> None:
    print(f"auto-exit: real {real_time:.2f} s, sim {sim_time:.2f} s")
    if screenshot is not None:
        application.base.win.saveScreenshot(Filename.from_os_specific(str(screenshot)))
    application.quit()


class DroneViewer(Entity):
    """Per-frame driver: advances the sim, then syncs all visuals to the new state."""

    def __init__(self, sim: Simulation, pilot: PilotUI, auto_exit: float | None = None,
                 screenshot: Path | None = None, key_script: KeyScript | None = None,
                 tuning: TuningPanel | None = None, recorder: TelemetryRecorder | None = None) -> None:
        super().__init__()
        self.sim = sim
        cfg = sim.cfg
        self.terrain = build_scene()

        self.shadow = Entity(model=disc_mesh(0.3), color=color.rgba32(0, 0, 0, 90), double_sided=True)
        self.drone = DroneModel(cfg)
        self.trail = LineEntity(color.rgba32(255, 220, 0, 200), thickness=2)
        self.wind_arrow = LineEntity(color.cyan, thickness=4)
        self.trail_points: deque = deque(maxlen=TRAIL_POINTS)
        self._next_trail_time = 0.0

        self.camera_rig = CameraRig()
        labels = [f"M{i + 1}\n{slot.position_label}" for i, slot in enumerate(cfg.motor.layout)]
        self.hud = Hud(sim, labels)
        self.pilot = pilot
        self.auto_exit = auto_exit
        self.screenshot = screenshot
        self.key_script = key_script
        self.real_time = 0.0
        self.tuning = tuning
        self.recorder = recorder
        self.tuning_text = Text(parent=camera.ui, position=(0.5 * camera.aspect_ratio - 0.02, 0.48),
                                origin=(0.5, 0.5), scale=0.8, color=color.white, enabled=False)
        self.tuning_backdrop = Backdrop(self.tuning_text)
        self.tuning_backdrop.enabled = False

    def reset(self) -> None:
        self.sim.reset()
        self.trail_points.clear()
        self._next_trail_time = 0.0

    def input(self, key: str) -> None:
        if key == "escape":
            application.quit()
        elif key == "c":
            self.camera_rig.toggle()
        elif handle_clock_key(self.sim, key):
            pass
        elif key == "backspace":
            self.reset()
        elif key == "g":
            self.terrain.toggle_grid()
        elif key == "scroll up":
            self.camera_rig.zoom(0.9)
        elif key == "scroll down":
            self.camera_rig.zoom(1.1)
        elif self.tuning is not None and self._tuning_key(key):
            return  # consumed by the tuning panel
        self.pilot.on_key(key)

    def _tuning_key(self, key: str) -> bool:
        t = self.tuning
        if key == "f1":
            t.visible = not t.visible
        elif not t.visible:
            return False
        elif key == "tab":
            t.select_next()
        elif key in ("[", ",", "comma"):
            t.adjust(-1)
        elif key in ("]", ".", "period"):
            t.adjust(+1)
        else:
            return False
        return True

    def _poll_keys(self) -> None:
        scripted: set[str] = set()
        if self.key_script is not None:
            for key in self.key_script.due(self.real_time):
                self.input(key)
            scripted = self.key_script.held
        watched = self.pilot.watched_keys()
        self.pilot.set_held({k for k in watched if held_keys[k]} | (scripted & watched))

    def update(self) -> None:
        dt = time.dt
        self.real_time += dt
        self._poll_keys()
        sim_dt_before = self.sim.time
        self.sim.advance(dt)
        sim_dt = self.sim.time - sim_dt_before
        if self.recorder is not None:
            self.recorder.maybe_record()
        if self.tuning is not None:
            self.tuning_text.enabled = self.tuning_backdrop.enabled = self.tuning.visible
            if self.tuning.visible:
                text = "\n".join(["LIVE TUNING", *self.tuning.lines(), "", TUNING_HELP])
                if text != self.tuning_text.text:  # rebuilding Ursina text is costly; only on change
                    self.tuning_text.text = text
                    self.tuning_backdrop.sync()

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
        self.hud.mode_name = self.pilot.mode_name
        self.hud.extra_lines = self.pilot.info_lines()
        help_text = self.pilot.help_text()
        self.hud.help_text = (help_text + "\n" if help_text else "") + BASE_HELP
        self.hud.sync(self.camera_rig.mode)

        if self.auto_exit is not None and self.real_time >= self.auto_exit:
            finish_auto_exit(self.real_time, self.sim.time, self.screenshot)


def run_viewer(sim: Simulation, pilot: PilotUI, auto_exit: float | None = None,
               screenshot: Path | None = None, key_script: str | None = None,
               tuning: bool = True, telemetry_path: Path | None = None) -> None:
    """Open the 3D window and run until closed.

    tuning: offer the F1 live-tuning panel (wind, gusts, motor health, FC gains if the pilot
    has a flight controller). telemetry_path: record a CSV, written when the window closes.
    """
    app = open_window()
    fc = getattr(pilot, "fc", None)
    panel = TuningPanel(build_tuning_params(sim.world, fc)) if tuning else None
    recorder = None
    if telemetry_path is not None:
        def step_name() -> str:
            current = getattr(pilot, "current", None)
            return current.kind if current is not None else str(getattr(pilot, "mode", ""))
        recorder = TelemetryRecorder(sim, fc, step_name)

        def save() -> None:
            print(f"telemetry: {recorder.write_csv(telemetry_path)} ({len(recorder.rows)} rows)")
        atexit.register(save)  # runs however the window is closed
    DroneViewer(sim, pilot, auto_exit, screenshot, KeyScript(key_script) if key_script else None,
                panel, recorder)
    app.run()
