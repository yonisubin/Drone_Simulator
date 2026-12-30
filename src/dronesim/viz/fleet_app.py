"""Ursina viewer for fleets, with the setup screen in front of it when asked for."""

from __future__ import annotations

from collections import Counter, deque
from collections.abc import Callable
from pathlib import Path

import numpy as np
from ursina import Entity, Text, application, camera, color, destroy, scene, time

from dronesim.config import DroneConfig
from dronesim.control.fleet_setup import SetupForm
from dronesim.fleet.config import SMALL_FLEET, FleetConfig
from dronesim.fleet.coordinator import fleet_layout
from dronesim.fleet.flight_log import FleetReplay, FlightLog, ReplayCoordinator, default_log_path
from dronesim.fleet.motor_log import MotorLogRecorder, PositionRun, motor_log_path
from dronesim.headless import FleetRun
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
from dronesim.viz.drone_model import DroneModel, SimpleDroneModel, disc_mesh, set_local_transform
from dronesim.viz.hud import Backdrop, Hud
from dronesim.viz.setup_screen import DRONE_COLORS, SetupScreen
from dronesim.viz.transforms import to_ursina

TRAIL_POINTS = 1600      # shared by all drones, so big fleets get shorter trails
TRAIL_INTERVAL = 0.25    # s of sim time; coarser than the single-drone trail, as there are more to rebuild
PANEL_ROWS = 8           # drones listed at once
PANEL_CHARS = 58         # of a line, what fits on the screen
SEEK_STEP = 10.0         # s of flight per arrow key press during playback
COMPUTE_SLICE = 0.1      # s of computing per drawn frame, so the window keeps responding
GROUND_LINE_HEIGHT = 0.04  # m, keeps painted lines from flickering through the ground
SPEED_SMOOTHING = 1.0    # s, averaging time of the achieved-speed readout

HELP = ("N next drone | V whole fleet / one drone | C chase / orbit | G grid | right-drag orbit | scroll zoom\n"
        f"P pause | +/- speed | left/right skip {SEEK_STEP:g} s | Backspace restart | Esc quit")


def _flight_area(fleet: FleetConfig) -> tuple[np.ndarray, float]:
    """Centre and radius (m) of a circle around everywhere the plan sends a drone."""
    layout = fleet_layout(fleet)
    places = [fleet.pads, layout.assembly + layout.offsets, layout.deploy + layout.offsets]
    places += [d.role.path() for d in fleet.drones if d.role is not None]
    places += [np.array([*m.path, *m.hides]) for m in fleet.markers]
    points = np.vstack(places)
    center = (points.min(axis=0) + points.max(axis=0)) / 2
    return center, float(np.linalg.norm(points - center, axis=1).max())


class FleetViewer(Entity):
    """Per-frame driver: moves through the recorded flight, then syncs all visuals to the new state."""

    def __init__(self, sim: FleetReplay, coordinator: ReplayCoordinator) -> None:
        super().__init__()
        self.sim, self.coordinator = sim, coordinator
        self.selected = 0
        self.whole_fleet = True
        cfg, fleet = sim.cfg, coordinator.fleet
        n = len(sim.sims)
        pads = coordinator.pads
        center, reach = _flight_area(fleet)
        self.terrain = build_scene((pads[:, 0].max() + 4.0, pads[:, 1].min()), center, reach + 30.0)

        self.colors = [DRONE_COLORS[i % len(DRONE_COLORS)] for i in range(n)]
        self.crowd = n > SMALL_FLEET
        model = SimpleDroneModel if self.crowd else DroneModel
        self.models = [model(cfg, body_color=c) for c in self.colors]
        self.shadows = [Entity(model=disc_mesh(0.3), color=color.rgba32(0, 0, 0, 90), double_sided=True)
                        for _ in range(n)]
        self.labels = [Text(parent=scene, text=d.name, billboard=True, origin=(0, -0.5), color=c)
                       for d, c in zip(fleet.drones, self.colors)]
        self.trails = [LineEntity(color.rgba(c[0], c[1], c[2], 0.7), thickness=2) for c in self.colors]
        self.trail_points = [deque(maxlen=max(20, TRAIL_POINTS // n)) for _ in range(n)]
        self._next_trail_time = 0.0
        self._paint_ground()

        self.camera_rig = CameraRig()
        self.camera_rig.azimuth = np.radians(fleet.formation.heading) + np.pi
        self.camera_rig.elevation = np.radians(20)
        self.zoom = 1.0          # user zoom on top of the automatic whole-fleet distance
        self._fleet_distance = 30.0
        self._target: np.ndarray | None = None
        labels = [f"M{i + 1}\n{slot.position_label}" for i, slot in enumerate(cfg.motor.layout)]
        self.hud = Hud(sim.sims[0], labels)
        self.hud.clock = sim
        self.hud.help_text = HELP
        self.panel = Text(parent=camera.ui, position=(0.5 * camera.aspect_ratio - 0.72, 0.48), scale=0.8,
                          origin=(-0.5, 0.5))
        self.panel_backdrop = Backdrop(self.panel)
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
        self.markers = []
        for m in self.coordinator.fleet.markers:
            box = Entity(model="cube", color=color.red)
            self.markers.append((m, box, Text(parent=scene, text=m.name, billboard=True, scale=25, origin=(0, -0.5))))
            if m.speed:
                LineEntity(color.red, thickness=1).set_points([(*p, GROUND_LINE_HEIGHT) for p in m.path])
            for hide in m.hides:
                spot = Entity(model=disc_mesh(1.2), color=color.rgba32(20, 50, 20, 200), double_sided=True)
                set_local_transform(spot, translation=(*hide, 0.02))
        self._place_markers()

    def _place_markers(self) -> None:
        for (m, box, label), (x, y, hidden) in zip(self.markers, self.sim.targets):
            text = f"{m.name} (hiding)" if hidden else m.name
            if label.text != text:
                label.text, box.color = text, color.gray if hidden else color.red
            set_local_transform(box, translation=(x, y, 0.5), scale=(0.8, 0.8, 1.0))
            label.position = to_ursina((x, y, 1.5))

    def reset(self) -> None:
        self.sim.reset()
        self._restart_trails()

    def _restart_trails(self) -> None:
        for points in self.trail_points:
            points.clear()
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
        elif key == "g":
            self.terrain.toggle_grid()
        elif key.removesuffix(" hold") in ("left arrow", "right arrow"):
            self.sim.seek(self.sim.time + (SEEK_STEP if key.startswith("right") else -SEEK_STEP))
            self._restart_trails()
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

        new_trail_point = self.sim.time >= self._next_trail_time
        if new_trail_point:
            self._next_trail_time = self.sim.time + TRAIL_INTERVAL * max(1.0, self.sim.time_scale)
        for i, sim in enumerate(self.sim.sims):
            s, motors = sim.world.drone.state, sim.world.drone.motors
            self.models[i].sync(s.position, s.quat, motors.omega, motors.cfg.omega_max, sim_dt)
            set_local_transform(self.shadows[i], translation=(s.position[0], s.position[1], 0.01))
            if new_trail_point:
                self.trail_points[i].append(s.position.copy())
                self.trails[i].set_points(list(self.trail_points[i]))
        self._place_markers()
        self._move_camera(dt)
        self._sync_labels()

        fleet = self.coordinator.fleet
        self.hud.sim = self.sim.sims[self.selected]
        self.hud.mode_name = f"FLEET {fleet.name}, showing {fleet.drones[self.selected].name}"
        self.hud.extra_lines = [f"step    {self.coordinator.step_text(self.selected)}"]
        self.hud.sync("whole fleet" if self.whole_fleet else self.camera_rig.mode)
        if self.hud.sim.world.drone.body.crashed:
            self.hud.status.text = "LOST"       # the others fly on, so no advice to restart
        text = self._panel_text()
        if text != self.panel.text:  # rebuilding Ursina text is costly; only on change
            self.panel.text = text
            self.panel_backdrop.sync()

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
            self.labels[i].enabled = not self.crowd or i == self.selected
            if not self.labels[i].enabled:
                continue
            place = to_ursina(p + np.array([0.0, 0.0, 0.35]))
            self.labels[i].position = place
            # Same size on screen whatever the distance.
            self.labels[i].scale = 0.9 * max(1.0, float((camera.position - self.labels[i].position).length()))

    def _panel_text(self) -> str:
        c = self.coordinator
        done = "  END OF FLIGHT" if c.finished else ""
        clock = f"{self.sim.time:.0f} of {self.sim.duration:.0f} s"
        lines = [f"FLEET   {clock}   speed x{self.achieved:.1f} of real time{done}"]
        lost = c.lost
        phases = ["LOST" if i in lost else phase for i, phase in enumerate(c.phases)]
        n = len(phases)
        if n > PANEL_ROWS:
            lines.append("  " + ", ".join(f"{k} {phase}" for phase, k in Counter(phases).most_common()))
        first = min(max(0, self.selected - PANEL_ROWS // 2), max(0, n - PANEL_ROWS))
        for i in range(first, min(n, first + PANEL_ROWS)):
            phase = f"LOST: {lost[i]}" if i in lost else phases[i]
            name = c.fleet.drones[i].name
            lines.append(f"{'>' if i == self.selected else ' '} {name:8s} {phase:10s} {c.report(i)}"[:PANEL_CHARS])
        return "\n".join(lines)


class ComputeScreen(Entity):
    """Computes a flight in its two stages, a slice per frame, and shows how far it is."""

    LINES = 14

    def __init__(self, fleet: FleetConfig, build: Callable, cancel_text: str, want_csvs: bool,
                 log_path: Path) -> None:
        super().__init__()
        self.fleet, self.build, self.want_csvs, self.log_path = fleet, build, want_csvs, log_path
        self.run: FleetRun | None = None                # stage 1: fly it, logging the motor power
        self.positions: PositionRun | None = None       # stage 2: positions from the motor log
        self.stopped = False
        self.messages: list[str] = []
        Text.default_font = "VeraMono.ttf"
        self.root = Entity(parent=camera.ui)
        Entity(parent=self.root, model="quad", scale=(4, 2), z=1, color=color.rgb32(22, 26, 33))
        Text(parent=self.root, use_tags=False, text=f"SIMULATING {fleet.name}: {len(fleet.drones)} drones",
             position=(-0.8, 0.42), scale=1.5, origin=(-0.5, 0))
        self.status = Text(parent=self.root, use_tags=False, text="preparing the drones ...", position=(-0.8, 0.34),
                           scale=0.95, origin=(-0.5, 0), color=color.lime)
        self.history = Text(parent=self.root, use_tags=False, text=" ", position=(-0.8, 0.26), scale=0.85,
                            origin=(-0.5, 0.5))
        Text(parent=self.root, use_tags=False,
             text=f"Enter: end the flight here and watch this much   |   Esc: {cancel_text}",
             position=(-0.8, -0.44), scale=0.8, origin=(-0.5, 0), color=color.gray)
        self._frames = 0

    @property
    def done(self) -> bool:
        return self.positions is not None and self.positions.done

    def input(self, key: str) -> None:
        if key == "enter":
            self.stopped = True

    def work(self) -> None:
        self._frames += 1
        if self._frames < 3:
            return  # let the window draw itself first: building a big fleet takes a moment
        if self.run is None:
            sim, coordinator = self.build(self.fleet)
            self.motor_recorder = MotorLogRecorder(sim, coordinator)
            self.csv_recorders = fleet_recorders(sim, coordinator) if self.want_csvs else []
            self.run = FleetRun(sim, coordinator, [self.motor_recorder, *self.csv_recorders])
        if self.positions is not None:
            self.positions.work(COMPUTE_SLICE)
            self.status.text = f"stage 2 of 2, positions from the motor log: {100 * self.positions.progress:.0f}%"
            return
        messages = self.run.work(COMPUTE_SLICE)
        for message in messages:
            print(message)
        r = self.run.result()
        self.status.text = (f"stage 1 of 2, motor power: {r.sim_time:.0f} s of flight in {r.wall_time:.0f} s   "
                            f"({r.sim_time / max(r.wall_time, 1e-9):.2f}x real time)")
        if messages:
            self.messages = (self.messages + messages)[-self.LINES:]
            self.history.text = "\n".join(self.messages)
        if self.run.done or self.stopped:
            self._finish_stage_1()

    def _finish_stage_1(self) -> None:
        print("\n".join(self.run.summary()))
        motor_log = self.motor_recorder.log(self.run.result().outcome)
        try:
            print(f"motor log: {motor_log.save(motor_log_path(self.log_path))}")
        except OSError as e:  # the flight can still be watched now
            print(f"could not save the motor log: {e}")
        self.positions = PositionRun(motor_log)

    def close(self) -> None:
        destroy(self.root)
        destroy(self)


class FleetApp(Entity):
    """Shows the setup screen (if wanted), computes the flight, then plays it back.
    Also runs scripted keys and auto-exit."""

    def __init__(self, cfg: DroneConfig, build: Callable | None = None, form: SetupForm | None = None,
                 telemetry_path: Path | None = None, log_path: Path | None = None, auto_exit: float | None = None,
                 screenshot: Path | None = None, key_script: str | None = None) -> None:
        super().__init__()
        self.cfg, self.build, self.form = cfg, build, form
        self.telemetry_path, self.log_path = telemetry_path, log_path
        self.auto_exit, self.screenshot = auto_exit, screenshot
        self.key_script = KeyScript(key_script) if key_script else None
        self.real_time = 0.0
        self.compute: ComputeScreen | None = None
        self.viewer: FleetViewer | None = None
        self.screen = SetupScreen(form) if form is not None else None

    def launch(self, fleet: FleetConfig) -> None:
        self.compute = ComputeScreen(fleet, self.build, "quit" if self.form is None else "back to setup",
                                     self.telemetry_path is not None, self.log_path or default_log_path(fleet.name))

    def show_log(self, log: FlightLog) -> None:
        replay = FleetReplay(self.cfg, log)
        self.viewer = FleetViewer(replay, ReplayCoordinator(replay))

    def _save_csvs(self, recorders, coordinator) -> None:
        paths = write_fleet_csvs(recorders, coordinator, self.telemetry_path)
        print(f"telemetry: {', '.join(str(p) for p in paths)}")

    def _finish_compute(self) -> None:
        c, self.compute = self.compute, None
        if c.positions.warning:
            print(c.positions.warning)
        log = c.positions.log()
        try:
            path = log.save(c.log_path)
            print(f"watch it again with: main.py --mode replay --replay {path}")
            if c.csv_recorders:
                self._save_csvs(c.csv_recorders, c.run.coordinator)
        except OSError as e:  # the flight can still be watched now
            print(f"could not save the flight: {e}")
        c.close()
        self.show_log(log)

    def input(self, key: str) -> None:
        if key != "escape":
            return
        if self.compute is not None and self.form is not None:
            self.compute.close()
            self.compute = None
            self.form.start_requested = False
            self.screen = SetupScreen(self.form)
        else:
            application.quit()

    def _press_scripted(self, key: str) -> None:
        if key == "escape":
            self.input(key)
        elif self.screen is not None and len(key) == 1:
            self.screen.text_input(key)
        else:
            (self.screen or self.compute or self.viewer).input(key)

    def update(self) -> None:
        self.real_time += time.dt
        if self.key_script is not None:
            for key in self.key_script.due(self.real_time):
                self._press_scripted(key)
        if self.screen is not None and self.form.start_requested:
            self.screen.close()
            self.screen = None
            self.launch(self.form.fleet)
        elif self.compute is not None:
            self.compute.work()
            if self.compute.done:
                self._finish_compute()
        if self.auto_exit is not None and self.real_time >= self.auto_exit:
            finish_auto_exit(self.real_time, self.viewer.sim.time if self.viewer else 0.0, self.screenshot)


def run_fleet_viewer(fleet: FleetConfig, build: Callable, cfg: DroneConfig, setup: bool, fleet_dir: Path,
                     fleet_file: str | None = None, **options) -> None:
    """Open the window and run until closed.

    build: FleetConfig -> (FleetSimulation, Coordinator). setup: start with the setup screen,
    filled in from `fleet`. options: see `FleetApp`.
    """
    app = open_window()
    fleet_app = FleetApp(cfg, build, SetupForm(fleet, fleet_dir, fleet_file) if setup else None, **options)
    if not setup:
        fleet_app.launch(fleet)
    app.run()


def run_fleet_replay(cfg: DroneConfig, log: FlightLog, **options) -> None:
    """Watch a flight that was computed earlier."""
    app = open_window()
    FleetApp(cfg, **options).show_log(log)
    app.run()
