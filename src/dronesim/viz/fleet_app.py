"""Ursina viewer for fleets, with the setup screen in front of it when asked for."""

from __future__ import annotations

import atexit
from collections import deque
from collections.abc import Callable
from pathlib import Path

import numpy as np
from ursina import Entity, Text, application, camera, color, scene, time

from dronesim.control.fleet_setup import SetupForm
from dronesim.fleet.config import FleetConfig
from dronesim.fleet.coordinator import Coordinator
from dronesim.fleet.simulation import FleetSimulation
from dronesim.math3d import quat_to_euler
from dronesim.telemetry import fleet_recorders, write_fleet_csvs
from dronesim.viz.app import (
    CameraRig,
    KeyScript,
    LineEntity,
    build_scene,
    finish_auto_exit,
    handle_clock_key,
    open_window,
)
from dronesim.viz.drone_model import DroneModel, disc_mesh, set_local_transform
from dronesim.viz.hud import Hud
from dronesim.viz.setup_screen import DRONE_COLORS, SetupScreen
from dronesim.viz.transforms import to_ursina

TRAIL_POINTS = 200
TRAIL_INTERVAL = 0.25    # s of sim time; coarser than the single-drone trail, as there are 8 to rebuild
GROUND_LINE_HEIGHT = 0.04  # m, keeps painted lines from flickering through the ground
SPEED_SMOOTHING = 1.0    # s, averaging time of the achieved-speed readout

HELP = ("N next drone | V whole fleet / one drone | C chase / orbit | right-drag orbit | scroll zoom\n"
        "P pause | +/- speed | Backspace restart | Esc quit")


class FleetViewer(Entity):
    """Per-frame driver: advances the fleet, then syncs all visuals to the new state."""

    def __init__(self, sim: FleetSimulation, coordinator: Coordinator, recorders=()) -> None:
        super().__init__()
        self.sim, self.coordinator, self.recorders = sim, coordinator, recorders
        self.selected = 0
        self.whole_fleet = True
        cfg, fleet = sim.cfg, coordinator.fleet
        n = len(sim.sims)
        pads = coordinator.pads
        build_scene(pole=(pads[:, 0].max() + 4.0, pads[:, 1].min()))

        self.colors = [DRONE_COLORS[i % len(DRONE_COLORS)] for i in range(n)]
        self.models = [DroneModel(cfg, body_color=c) for c in self.colors]
        self.shadows = [Entity(model=disc_mesh(0.3), color=color.rgba32(0, 0, 0, 90), double_sided=True)
                        for _ in range(n)]
        self.labels = [Text(parent=scene, text=d.name, billboard=True, origin=(0, -0.5), color=c)
                       for d, c in zip(fleet.drones, self.colors)]
        self.trails = [LineEntity(color.rgba(c[0], c[1], c[2], 0.7), thickness=2) for c in self.colors]
        self.trail_points = [deque(maxlen=TRAIL_POINTS) for _ in range(n)]
        self._next_trail_time = 0.0
        self._paint_ground()

        self.camera_rig = CameraRig()
        self.camera_rig.azimuth = np.radians(fleet.formation.heading) + np.pi
        self.camera_rig.elevation = np.radians(30)
        self.zoom = 1.0          # user zoom on top of the automatic whole-fleet distance
        self._fleet_distance = 30.0
        self._target: np.ndarray | None = None
        labels = [f"M{i + 1}\n{slot.position_label}" for i, slot in enumerate(cfg.motor.layout)]
        self.hud = Hud(sim.sims[0], labels)
        self.hud.clock = sim
        self.hud.help_text = HELP
        self.panel = Text(parent=camera.ui, position=(0.5 * camera.aspect_ratio - 0.72, 0.48), scale=0.8,
                          origin=(-0.5, 0.5))
        self.achieved = 0.0

    def _paint_ground(self) -> None:
        """Pads, work areas in each drone's colour, and markers."""
        for i, d in enumerate(self.coordinator.fleet.drones):
            pad = Entity(model=disc_mesh(0.6), color=self.colors[i], double_sided=True)
            set_local_transform(pad, translation=(*d.pad, 0.005))
            if d.role is None:
                continue
            outline = d.role.outline()
            if len(outline) > 1:
                LineEntity(self.colors[i], thickness=3).set_points([(*p, GROUND_LINE_HEIGHT) for p in outline])
            else:
                spot = Entity(model=disc_mesh(1.0), color=self.colors[i], double_sided=True)
                set_local_transform(spot, translation=(*outline[0], 0.01))
        for name, (x, y) in self.coordinator.fleet.markers:
            box = Entity(model="cube", color=color.red)
            set_local_transform(box, translation=(x, y, 0.5), scale=(0.8, 0.8, 1.0))
            Text(parent=scene, text=name, billboard=True, scale=25, origin=(0, -0.5),
                 position=to_ursina((x, y, 1.5)))

    def reset(self) -> None:
        self.sim.reset()
        for points in self.trail_points:
            points.clear()
        for recorder in self.recorders:
            recorder.clear()
        self._next_trail_time = 0.0

    def input(self, key: str) -> None:
        if key == "escape":
            application.quit()
        elif key == "n":
            self.selected = (self.selected + 1) % len(self.models)
        elif key == "v":
            self.whole_fleet = not self.whole_fleet
            self.zoom = 1.0
        elif key == "c":
            self.camera_rig.toggle()
        elif key == "backspace":
            self.reset()
        elif key in ("scroll up", "scroll down"):
            factor = 0.9 if key == "scroll up" else 1.1
            if self.whole_fleet:
                self.zoom = float(np.clip(self.zoom * factor, 0.2, 5.0))
            else:
                self.camera_rig.zoom(factor)
        else:
            handle_clock_key(self.sim, key)

    def update(self) -> None:
        dt = time.dt
        before = self.sim.time
        if not self.coordinator.finished:
            self.sim.advance(dt)
        sim_dt = self.sim.time - before
        if dt > 0:
            self.achieved += min(1.0, dt / SPEED_SMOOTHING) * (sim_dt / dt - self.achieved)
        for recorder in self.recorders:
            recorder.maybe_record()

        new_trail_point = self.sim.time >= self._next_trail_time
        if new_trail_point:
            self._next_trail_time = self.sim.time + TRAIL_INTERVAL
        for i, sim in enumerate(self.sim.sims):
            s, motors = sim.world.drone.state, sim.world.drone.motors
            self.models[i].sync(s.position, s.quat, motors.omega, motors.cfg.omega_max, sim_dt)
            set_local_transform(self.shadows[i], translation=(s.position[0], s.position[1], 0.01))
            if new_trail_point:
                self.trail_points[i].append(s.position.copy())
                self.trails[i].set_points(list(self.trail_points[i]))
        self._move_camera(dt)
        self._sync_labels()

        fleet = self.coordinator.fleet
        self.hud.sim = self.sim.sims[self.selected]
        self.hud.mode_name = f"FLEET {fleet.name}, showing {fleet.drones[self.selected].name}"
        step = self.coordinator.runners[self.selected].current
        self.hud.extra_lines = [f"step    {step.describe() if step is not None else 'done'}"]
        self.hud.sync("whole fleet" if self.whole_fleet else self.camera_rig.mode)
        text = self._panel_text()
        if text != self.panel.text:  # rebuilding Ursina text is costly; only on change
            self.panel.text = text

    def _move_camera(self, dt: float) -> None:
        positions = self.sim.positions
        if self.whole_fleet:
            low, high = positions.min(axis=0), positions.max(axis=0)
            target = (low + high) / 2
            wanted = max(10.0, 1.1 * float(np.linalg.norm(high - low)))
            blend = min(1.0, 2.0 * dt)
            self._fleet_distance += blend * (wanted - self._fleet_distance)
            self._target = target if self._target is None else self._target + blend * (target - self._target)
            own, mode = self.camera_rig.distance, self.camera_rig.mode
            self.camera_rig.distance, self.camera_rig.mode = self._fleet_distance * self.zoom, "orbit"
            self.camera_rig.update(self._target, 0.0, dt)
            self.camera_rig.distance, self.camera_rig.mode = own, mode
        else:
            s = self.sim.sims[self.selected].world.drone.state
            self._target = s.position.copy()
            self.camera_rig.update(s.position, quat_to_euler(s.quat)[2], dt)

    def _sync_labels(self) -> None:
        for i, p in enumerate(self.sim.positions):
            place = to_ursina(p + np.array([0.0, 0.0, 0.35]))
            self.labels[i].position = place
            # Same size on screen whatever the distance.
            self.labels[i].scale = 0.9 * max(1.0, float((camera.position - self.labels[i].position).length()))

    def _panel_text(self) -> str:
        c = self.coordinator
        done = "  ALL DONE" if c.finished else ""
        lines = [f"FLEET   speed x{self.achieved:.1f} of real time{done}"]
        for i, d in enumerate(c.fleet.drones):
            phase = f"LOST: {c.lost[i]}" if i in c.lost else c.phases[i]
            report = d.role.report() if d.role is not None and c.phases[i] not in ("waiting", "take-off") else ""
            lines.append(f"{'>' if i == self.selected else ' '} {d.name:8s} {phase:10s} {report[:44]}")
        return "\n".join(lines)


class FleetApp(Entity):
    """Shows the setup screen (if wanted), then the flight. Also runs scripted keys and auto-exit."""

    def __init__(self, fleet: FleetConfig, build: Callable, form: SetupForm | None, telemetry_path: Path | None,
                 auto_exit: float | None, screenshot: Path | None, key_script: KeyScript | None) -> None:
        super().__init__()
        self.build, self.telemetry_path = build, telemetry_path
        self.auto_exit, self.screenshot, self.key_script = auto_exit, screenshot, key_script
        self.real_time = 0.0
        self.form = form
        self.screen = SetupScreen(form) if form is not None else None
        self.viewer: FleetViewer | None = None
        if form is None:
            self.launch(fleet)

    def launch(self, fleet: FleetConfig) -> None:
        sim, coordinator = self.build(fleet)
        recorders = fleet_recorders(sim, coordinator) if self.telemetry_path is not None else []
        if recorders:
            def save() -> None:
                paths = write_fleet_csvs(recorders, coordinator, self.telemetry_path)
                print(f"telemetry: {', '.join(str(p) for p in paths)}")
            atexit.register(save)  # runs however the window is closed
        self.viewer = FleetViewer(sim, coordinator, recorders)

    def input(self, key: str) -> None:
        if key == "escape":  # the flight handles it too, but the setup screen has to quit as well
            application.quit()

    def update(self) -> None:
        self.real_time += time.dt
        if self.key_script is not None:
            for key in self.key_script.due(self.real_time):
                target = self.screen or self.viewer
                if self.screen is not None and len(key) == 1:
                    self.screen.text_input(key)
                else:
                    target.input(key)
        if self.screen is not None and self.form.start_requested:
            self.screen.close()
            self.screen = None
            self.launch(self.form.fleet)
        if self.auto_exit is not None and self.real_time >= self.auto_exit:
            finish_auto_exit(self.real_time, self.viewer.sim.time if self.viewer else 0.0, self.screenshot)


def run_fleet_viewer(fleet: FleetConfig, build: Callable, setup: bool, fleet_dir: Path, fleet_file: str | None = None,
                     telemetry_path: Path | None = None, auto_exit: float | None = None,
                     screenshot: Path | None = None, key_script: str | None = None) -> None:
    """Open the window and run until closed.

    build: FleetConfig -> (FleetSimulation, Coordinator). setup: start with the setup screen,
    filled in from `fleet`.
    """
    app = open_window()
    FleetApp(fleet, build, SetupForm(fleet, fleet_dir, fleet_file) if setup else None, telemetry_path, auto_exit,
             screenshot, KeyScript(key_script) if key_script else None)
    app.run()
